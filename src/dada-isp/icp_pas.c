/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 PASSIVE_LEVEL Dual-ICP PAS loader, ICP v2.1 HFI transport,
 * and Xiaomi 15 (dada) OVX9100/S5KJN5 CCI probe.
 *
 * Uses the proven Xiaomi 15 SCM PAS pattern (dada-sensors/adsp_pas.c +
 * dada-accelerators/gpu-pas.c):
 *  - Runs at PASSIVE_LEVEL with interrupts enabled (QCOM_SCM_QUIRK_A6 + WAITQ).
 *  - Verifies carveouts 0x9B300000 (ICP0, 8 MiB) & 0x9BB00000 (ICP1, 8 MiB)
 *    are excluded from Windows RAM ranges (reserved in UEFI Dada_Reserved_5).
 *  - Loads CAMERA_ICP.mdt/.b* (PAS 0x21) and CAMERA_ICP_1.mdt/.b* (PAS 0x32)
 *    from \??\C:\ProgramData\Dada\Isp\firmware\ into WC carveouts, unmaps
 *    before PAS_AUTH_AND_RESET, and performs ICP v2.1 CSR + HFI handshake.
 *  - Never writes to Apps SMMU 0x15000000 directly (read-only route audit).
 */
#include "isp.h"
#include "titan980.h"
#include "sensor_bus.h"
#include "aaa_ctrl.h"
#include "actuator_ois_flash.h"
#include "../platform/lock.h"
#include "../platform/pkg_dir.h"
#include "smmu_legacy_compat.h"
#include "../qcom-cam/mnoc-qos.h"

#define CMD_DB_MAGIC                  0x0C0330DBu
#define RSC_TCS_OFF                   0x0D00u
#define RSC_TCS_STRIDE                0x02A0u
#define RSC_ACTIVE_TCS                3u
#define RSC_AMC_ENABLE                (1u << 16)
#define RSC_AMC_TRIGGER               (1u << 24)
#define RSC_MSGID_WRITE_ACK           (8u | (1u << 8) | (1u << 16))
#define RSC_MSGID_READ_ACK            (8u | (1u << 8))
#define RSC_CMD_DONE                  ((1u << 8) | (1u << 16))

#define QCOM_SCM_FN_PAS_INIT_IMAGE     0x42000201ULL
#define QCOM_SCM_FN_PAS_MEM_SETUP      0x42000202ULL
#define QCOM_SCM_FN_PAS_AUTH_AND_RESET 0x42000205ULL
#define QCOM_SCM_FN_PAS_SHUTDOWN       0x42000206ULL
#define QCOM_SCM_FN_SET_REMOTE_STATE   0x4200010AULL
#define QCOM_SCM_FN_WAITQ_ACK          0x42002401ULL
#define QCOM_SCM_FN_WAITQ_RESUME       0x42002402ULL
#define QCOM_SCM_FN_WAITQ_GET_WQ_CTX   0xC2002403ULL
#define QCOM_SCM_FN_CAM_UPDATE_QOS     0x4200180aULL

#define QCOM_SCM_INTERRUPTED           1
#define QCOM_SCM_WAITQ_SLEEP           2

#ifndef DADA_ISP_STREAM_FLAG_STILL
#define DADA_ISP_STREAM_FLAG_STILL     0x00000040u
#endif
#define QCOM_SCM_WAITQ_WAKE            3
#define QCOM_SCM_V2_EBUSY              (-12)

typedef struct {
    ULONGLONG a0, a1, a2, a3, a6;
} ISP_SMC_RES;

typedef struct {
    ULONG Addr;
    ULONG Orig[3];
    ULONG Count;
} ISP_RPMH_VOTE;

typedef struct {
    PUCHAR  Base;
    ULONG   Offset;
    ULONG   Original;
    ULONG   OriginalCfg;
    BOOLEAN IsRcg;
} ISP_REG_SAVE;

typedef struct {
    ULONG CoreIndex;
    ULONG PasId;
    ULONGLONG CarveoutPhys;
    ULONG CarveoutSize;
    ULONGLONG CsrPhys;
    ULONGLONG IrqPhys;
    const WCHAR *FwPrefix;
    PUCHAR SharedVa;
    PHYSICAL_ADDRESS SharedPa;
    DADA_HFI_REGION_LAYOUT HfiLayout;
    DADA_ISP_CORE_STATE State;
    BOOLEAN Booted;
    BOOLEAN RemoteStateSet;
    BOOLEAN SysInitDone;
    BOOLEAN UbwcCfgDone;
    BOOLEAN HwWedged;
    BOOLEAN UnsafeToTeardown;
    BOOLEAN LastNrtErrSeen;
    ULONG   LastNrtErrPtype;
    ULONG   LastNrtErrVld;
    ULONG   LastNrtErrLog0;
    ULONG   LastNrtErrLog1;
    ULONG   ActiveOfeHandle;
    ULONG   ActiveOfeHandleType;
    ULONG   ActiveIpeHandle;
    PEX_TIMER HfiWaitTimer;
    KEVENT    HfiWaitEvent;
    BOOLEAN   HfiWaitEventInit;
} ISP_CORE_RUNTIME;

static ISP_CORE_RUNTIME gCores[2] = {
    {
        .CoreIndex = 0u,
        .PasId = DADA_ICP0_PAS_ID,
        .CarveoutPhys = DADA_ICP0_MEM_PHYS,
        .CarveoutSize = DADA_ICP0_MEM_SIZE,
        .CsrPhys = DADA_ICP0_CSR_PHYS,
        .IrqPhys = DADA_ICP0_IRQ_PHYS,
        .FwPrefix = L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\CAMERA_ICP",
    },
    {
        .CoreIndex = 1u,
        .PasId = DADA_ICP1_PAS_ID,
        .CarveoutPhys = DADA_ICP1_MEM_PHYS,
        .CarveoutSize = DADA_ICP1_MEM_SIZE,
        .CsrPhys = DADA_ICP1_CSR_PHYS,
        .IrqPhys = DADA_ICP1_IRQ_PHYS,
        .FwPrefix = L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\CAMERA_ICP_1",
    }
};

typedef struct {
    ULONG RefCount;
    PUCHAR Db;
    PUCHAR Rsc;
    PUCHAR Gcc;
    PUCHAR Camcc;
    ISP_RPMH_VOTE Votes[16];
    ULONG VoteCount;
    ISP_REG_SAVE Saves[64];
    ULONG SaveCount;
    ULONG BcmAfter[4]; /* MM0, MM1, SH1, ACV post-vote RPMh readback */
} ISP_TOP_POWER;

static ISP_TOP_POWER gTopPower = {0};

typedef struct {
    ULONG RefCount;
    BOOLEAN TopAcquired;
    BOOLEAN CrmOwned;
    BOOLEAN CpasBusOn;
    BOOLEAN SmmuReady;
    PUCHAR Crm;
    PUCHAR Cpas;
    PUCHAR Mnoc;
    PUCHAR CamnocNrt;
    ISP_RPMH_VOTE BcmVotes[8];
    ULONG BcmVoteCount;
    ISP_REG_SAVE BusSaves[96];
    ULONG BusSaveCount;
    ISP_REG_SAVE CrmCfgSaves[4];
    ULONG CrmCfgSaveCount;
    ISP_REG_SAVE MnocSaves[8];
    ULONG MnocSaveCount;
    ISP_REG_SAVE CamnocSaves[4];
    ULONG CamnocSaveCount;
    ULONG CrmOriginal;
    ULONG CrmBwStates[2];
    ULONG CrmPerfMask;
    ULONG CrmPerfOriginal[RTL_NUMBER_OF(kPerfDomains)];
    ULONG CrmPerfStates[RTL_NUMBER_OF(kPerfDomains)][2];
    NTSTATUS QosStatus;
    NTSTATUS QosMode1Status;
    NTSTATUS SfTbuStatus;
    NTSTATUS OfeTbuStatus;
    NTSTATUS IpeTbuStatus;
    NTSTATUS HfTbuStatus;
    ULONGLONG SfTbuSample[8];
    ULONGLONG HfTbuSample[8];
    ULONG SmmuCb0;
    ULONG SmmuCb1;
    BOOLEAN SmmuStage1Supported;
    BOOLEAN SmmuSinkholeActive;
    PUCHAR SmmuSinkAllocVa;
    ULONG SmmuSinkAllocBytes;
    PUCHAR SmmuSinkLoVa;
    ULONGLONG SmmuSinkLoPa;
    PUCHAR SmmuSinkHiVa;
    ULONGLONG SmmuSinkHiPa;
} ISP_ICP_BUS;

static ISP_ICP_BUS gIcpBus = {0};
static WDFDEVICE gIspDevice = NULL;

typedef struct _ISP_STREAM_STATE {
    BOOLEAN          Active;
    BOOLEAN          Closing;
    ULONG            Handle;
    WDFFILEOBJECT    OwnerFile;
    ULONG            LensId;
    ULONG            NativeWidth;
    ULONG            NativeHeight;
    ULONG            NativeStride;
    ULONG            RawFrameBytes;
    ULONG            OutputWidth;
    ULONG            OutputHeight;
    ULONG            OutputStride;
    ULONG            OutputFrameBytes;
    ULONG            BayerOrder;
    ULONG            Flags;
    ULONG            TimeoutMs;
    ULONG            RequestedFps;
    ULONG            OisMode;
    ULONG            ActiveSlotCount;
    BOOLEAN          Synthetic;
    BOOLEAN          UseOfe;
    BOOLEAN          UseIpe;
    BOOLEAN          GrayL8;
    BOOLEAN          Enable3a;
    BOOLEAN          FlashSync;
    BOOLEAN          FlashTriggered;
    BOOLEAN          IsFallback;
    BOOLEAN          OutNv12Dirty;
    BOOLEAN          Last3aValid;
    BOOLEAN          PipelineEnabled;
    BOOLEAN          Pipe3StageEnabled;
    BOOLEAN          PipeOfeInFlight;
    BOOLEAN          PipeOfeHasIq;
    BOOLEAN          PipeIpeInFlight;
    BOOLEAN          PipeIpeHasIq;
    BOOLEAN          BootedIcp0ByStream;
    BOOLEAN          BootedIcp1ByStream;
    BOOLEAN          BusAcquiredByStream;
    volatile LONG    InFlightFrames;
    ULONG            FramesDelivered;
    ULONG            DroppedFrames;
    ULONG            HwFramesExecuted;
    DADA_SENSOR_STREAM *SensorStream;
    PUCHAR           Icp0CsrVa;
    PUCHAR           Icp1CsrVa;
    ULONG            PipeOfeMidIdx;
    ULONGLONG        PipeOfeRawPa;
    ULONG            PipeOfePackets;
    ULONG            PipeOfePairedMatch;
    DADA_HFI_IQ_3A_CFG PipeOfeIq;
    ULONG            PipeIpeOutIdx;
    ULONG            PipeIpeMidIdx;
    ULONG            PipeIpePackets;
    ULONG            PipeIpePairedMatch;
    DADA_HFI_IQ_3A_CFG PipeIpeIq;
    DADA_3A_STATS    Last3aStats;
    DADA_3A_OUTPUT   Last3aOut;
    ULONG            AeHoldoffFrames;
    ULONG            AfHoldoffFrames;
    ULONG            Applied3aGen;
    ULONG            PerfFrames;
    ULONGLONG        PerfPollTicks;
    ULONGLONG        PerfOfeTicks;
    ULONGLONG        PerfIpeTicks;
    ULONGLONG        PerfPostTicks;
    ULONGLONG        Perf3aTicks;
    ULONGLONG        PerfCopyTicks;
    UCHAR            PerfLumaSeq[16];
    ULONG            PerfLumaSeqCount;
    PUCHAR           RawSynthVa;
    ULONGLONG        RawSynthPa;
    ULONG            RawAllocBytes;
    PUCHAR           MidNv12Va;
    ULONGLONG        MidNv12Pa;
    PUCHAR           MidNv12BVa;
    ULONGLONG        MidNv12BPa;
    ULONG            MidNv12BAllocBytes;
    ULONG            MidNv12Stride;
    MEMORY_CACHING_TYPE MidNv12Caching;
    PUCHAR           OutNv12Va;
    ULONGLONG        OutNv12Pa;
    PUCHAR           OutNv12BVa;
    ULONGLONG        OutNv12BPa;
    ULONG            OutAllocBBytes;
    ULONG            OutNv12Stride;
    ULONG            OutAllocBytes;
    MEMORY_CACHING_TYPE OutNv12Caching;
    ULONG            Nv12AllocBytes;
    PUCHAR           CdmVa;
    ULONGLONG        CdmPa;
    ULONG            CdmAllocBytes;
    PUCHAR           IpeCdmVa;
    ULONGLONG        IpeCdmPa;
    ULONG            IpeCdmAllocBytes;
    PUCHAR           IpeScratchVa;
    ULONGLONG        IpeScratchPa;
    ULONG            IpeScratchAllocBytes;
    PUCHAR           RefDs64Va;
    ULONGLONG        RefDs64Pa;
    ULONG            RefDs64AllocBytes;
    ULONG            IpeRefFlags;
    ULONG            OfeHostCdmArrBytes;
    ULONG            OfeHostCdmTotBytes;
    ULONG            LastHwDiag;
    DADA_3A_CONTEXT  Ctx3a;
} ISP_STREAM_STATE;

static ISP_STREAM_STATE gStream = {0};
static WDFWAITLOCK gStreamLock = NULL;
static WDFWAITLOCK gStreamFrameLock = NULL;
static WDFWAITLOCK gPowerLock = NULL;
static WDFWAITLOCK gHfiLocks[2] = { NULL, NULL };
static WDFWAITLOCK g3aLock = NULL;
static DADA_3A_MANUAL_CTRL gPending3a[DADA_LENS_COUNT];
static BOOLEAN gPending3aSet[DADA_LENS_COUNT] = { FALSE, FALSE, FALSE, FALSE };
static ULONG gPending3aGen[DADA_LENS_COUNT] = { 0u, 0u, 0u, 0u };
static ULONG gLast3aLumaQ8[DADA_LENS_COUNT] = { 0u, 0u, 0u, 0u };
static ULONGLONG gLast3aSharpness[DADA_LENS_COUNT] = { 0ULL, 0ULL, 0ULL, 0ULL };
typedef struct _ISP_LAST_3A_STATE {
    BOOLEAN Valid;
    ULONG   ExpLines;
    ULONG   GainQ8;
    ULONG   GainRQ8;
    ULONG   GainGQ8;
    ULONG   GainBQ8;
    ULONG   VcmDac;
} ISP_LAST_3A_STATE;
static ISP_LAST_3A_STATE gLast3aState[DADA_LENS_COUNT];
static ULONG gNextStreamHandle = 1u;
static BOOLEAN gWarmIcpHeld = FALSE;
static BOOLEAN gWarmIcpBusHeld = FALSE;
static BOOLEAN gWarmHrTimerHeld = FALSE;
static WDFTIMER gWarmIcpTimer = NULL;
static BOOLEAN gShuttingDownDevice = FALSE;

static VOID AcquireIspHrTimerLocked(VOID) {
    if (!gWarmHrTimerHeld) {
        (VOID)ExSetTimerResolution(10000u, TRUE); /* 1.0 ms OS timer tick for fast bring-up & transitions */
        gWarmHrTimerHeld = TRUE;
    }
}

static VOID ReleaseIspHrTimerLocked(VOID) {
    if (gWarmHrTimerHeld) {
        (VOID)ExSetTimerResolution(0u, FALSE);
        gWarmHrTimerHeld = FALSE;
    }
}

static VOID BuildHfiIq3aFromParams(_In_ const DADA_3A_HW_IQ_PARAMS *iq, _Out_ DADA_HFI_IQ_3A_CFG *out_cfg) {
    RtlZeroMemory(out_cfg, sizeof(*out_cfg));
    out_cfg->gain_r_q8 = iq->gain_r_q8;
    out_cfg->gain_g_q8 = iq->gain_g_q8;
    out_cfg->gain_b_q8 = iq->gain_b_q8;
    out_cfg->digital_gain_q8 = iq->digital_gain_q8;
    RtlCopyMemory(out_cfg->ccm_q10, iq->ccm_q10, sizeof(out_cfg->ccm_q10));
    out_cfg->color_temp_k = iq->color_temp_k;
}

static NTSTATUS EnsureWaitLockLocal(WDFWAITLOCK *lock) {
    if (*lock != NULL) return STATUS_SUCCESS;
    if (gIspDevice == NULL) return STATUS_SUCCESS;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = gIspDevice;
    return WdfWaitLockCreate(&attrs, lock);
}

VOID DadaIspSetDevice(_In_opt_ WDFDEVICE device) {
    gIspDevice = device;
    if (device != NULL) {
        (VOID)EnsureWaitLockLocal(&gStreamLock);
        (VOID)EnsureWaitLockLocal(&gStreamFrameLock);
        (VOID)EnsureWaitLockLocal(&gPowerLock);
        (VOID)EnsureWaitLockLocal(&gHfiLocks[0]);
        (VOID)EnsureWaitLockLocal(&gHfiLocks[1]);
        (VOID)EnsureWaitLockLocal(&g3aLock);
        (VOID)DadaHwDevicesInit(device);
        (VOID)DadaSensorBusInit(device);
    } else {
        gStreamLock = NULL;
        gStreamFrameLock = NULL;
        gPowerLock = NULL;
        gHfiLocks[0] = NULL;
        gHfiLocks[1] = NULL;
        g3aLock = NULL;
        gWarmIcpTimer = NULL;
    }
}

static volatile LONG gIspBusy = 0;

static __forceinline ULONG Rd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}
static __forceinline USHORT Rd16(PUCHAR base, ULONG off) {
    return READ_REGISTER_USHORT((volatile USHORT *)(base + off));
}
static __forceinline VOID Wr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID SleepUs(ULONG us) {
    if (us <= 50u) {
        KeStallExecutionProcessor(us);
        return;
    }
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)us * 10LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static VOID SleepMs(ULONG ms) {
    SleepUs(ms * 1000u);
}

static NTSTATUS PollReg(PUCHAR base, ULONG off, ULONG mask, ULONG expected, ULONG timeout_us) {
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        if ((Rd32(base, off) & mask) == expected) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        SleepUs(20u);
    }
}

static PUCHAR MapMmio(ULONGLONG phys, ULONG size, BOOLEAN readonly) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, size, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static BOOLEAN IsCarveoutReserved(ULONGLONG base_phys, ULONG length) {
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (!ranges) return FALSE;
    BOOLEAN reserved = TRUE;
    for (ULONG i = 0; ranges[i].NumberOfBytes.QuadPart != 0; i++) {
        ULONGLONG rbase = (ULONGLONG)ranges[i].BaseAddress.QuadPart;
        ULONGLONG rend  = rbase + (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        if (rbase < base_phys + length && rend > base_phys) {
            reserved = FALSE;
            break;
        }
    }
    ExFreePool(ranges);
    return reserved;
}

/* ---- SMCCC / Qualcomm SCM with QUIRK_A6 + WAITQ ---- */
static __declspec(noinline) VOID SmcRaw(
    ULONGLONG fn_id, ULONGLONG arginfo,
    ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
    ULONGLONG quirk_a6, ISP_SMC_RES *out)
{
    register ULONGLONG x0 __asm__("x0") = fn_id;
    register ULONGLONG x1 __asm__("x1") = arginfo;
    register ULONGLONG x2 __asm__("x2") = a0;
    register ULONGLONG x3 __asm__("x3") = a1;
    register ULONGLONG x4 __asm__("x4") = a2;
    register ULONGLONG x5 __asm__("x5") = a3;
    register ULONGLONG x6 __asm__("x6") = quirk_a6;
    register ULONGLONG x7 __asm__("x7") = 0;

    __asm__ volatile(
        "dsb sy\n\t"
        "smc #0\n\t"
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
          "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
        :
        : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "cc", "memory"
    );

    out->a0 = x0;
    out->a1 = x1;
    out->a2 = x2;
    out->a3 = x3;
    out->a6 = x6;
}

static NTSTATUS ScmCall(ULONGLONG fn_id, ULONGLONG arginfo,
                        ULONGLONG a0, ULONGLONG a1, ULONGLONG a2,
                        DADA_ISP_CORE_STATE *st)
{
    PLATFORM_LOCK_GUARD pil_guard;
    RtlZeroMemory(&pil_guard, sizeof(pil_guard));
    NTSTATUS lock_st = PlatformPilLockAcquire(&pil_guard);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    NTSTATUS final_st = STATUS_DEVICE_BUSY;
    ULONGLONG req_fn = fn_id;
    ULONGLONG req_ai = arginfo;
    ULONGLONG req_a0 = a0, req_a1 = a1, req_a2 = a2;

    for (ULONG step = 0; step < 32u; step++) {
        ISP_SMC_RES res;
        ULONGLONG cur_fn = req_fn;
        ULONGLONG cookie = 0;
        const ULONGLONG end = KeQueryInterruptTime() + 30000000ULL; /* 3s */
        for (;;) {
            RtlZeroMemory(&res, sizeof(res));
            SmcRaw(cur_fn, req_ai, req_a0, req_a1, req_a2, 0, cookie, &res);
            if (st) {
                st->ScmCalls++;
                st->ScmStatus = (LONG)res.a0;
                st->ScmServiceResult = (ULONG)res.a1;
            }
            if ((LONG)res.a0 != QCOM_SCM_INTERRUPTED) break;
            if (st) st->ScmInterrupted++;
            if (KeQueryInterruptTime() >= end) { final_st = STATUS_IO_TIMEOUT; goto out; }
            if ((st && (st->ScmInterrupted & 31u) == 0u)) SleepMs(1u);
            cur_fn = res.a0;
            cookie = res.a6;
        }

        if ((LONG)res.a0 == QCOM_SCM_V2_EBUSY && req_fn == fn_id) {
            SleepMs(30u);
            continue;
        }
        if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP && (LONG)res.a0 != QCOM_SCM_WAITQ_WAKE) {
            final_st = (res.a0 == 0 && res.a1 == 0) ? STATUS_SUCCESS : STATUS_DEVICE_HARDWARE_ERROR;
            goto out;
        }

        const ULONGLONG wq = res.a1;
        const ULONGLONG ctx = res.a2;
        if ((LONG)res.a0 == QCOM_SCM_WAITQ_SLEEP) {
            BOOLEAN ready = FALSE;
            const ULONGLONG wend = KeQueryInterruptTime() + 30000000ULL;
            while (KeQueryInterruptTime() < wend) {
                ISP_SMC_RES wres;
                RtlZeroMemory(&wres, sizeof(wres));
                SmcRaw(QCOM_SCM_FN_WAITQ_GET_WQ_CTX, 0, 0, 0, 0, 0, 0, &wres);
                if (wres.a0 == 0 && wres.a1 == wq && (wres.a2 == 1 || wres.a2 == 2)) {
                    ready = TRUE;
                    break;
                }
                SleepMs(1u);
            }
            if (!ready) { final_st = STATUS_IO_TIMEOUT; goto out; }
            req_fn = QCOM_SCM_FN_WAITQ_RESUME;
        } else {
            req_fn = QCOM_SCM_FN_WAITQ_ACK;
        }
        req_ai = 1;
        req_a0 = ctx;
        req_a1 = 0;
        req_a2 = 0;
    }

out:
    (VOID)PlatformLockRelease(&pil_guard);
    return final_st;
}

/* ---- Read-only cmd-db & RPMh AMC helper ---- */
static NTSTATUS CmdDbLookup(PUCHAR db, const CHAR *name, ULONG *addr, ULONG *aux, ULONG *len) {
    ULONG key[2] = {0, 0};
    for (ULONG i = 0; i < 8u && name[i]; i++) key[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i & 3u));
    if (Rd32(db, 4u) != CMD_DB_MAGIC) return STATUS_DEVICE_CONFIGURATION_ERROR;
    for (ULONG h = 0; h < 8u; h++) {
        ULONG sh = 8u + h * 16u;
        USHORT slv = Rd16(db, sh);
        USHORT cnt = Rd16(db, sh + 6u);
        ULONG start = 144u + Rd16(db, sh + 2u);
        ULONG data  = 144u + Rd16(db, sh + 4u);
        if (!slv || cnt > 2048u || start + (ULONG)cnt * 24u > DADA_CMD_DB_SIZE) continue;
        for (ULONG i = 0; i < cnt; i++) {
            ULONG e = start + i * 24u;
            if (Rd32(db, e) != key[0] || Rd32(db, e + 4u) != key[1]) continue;
            *addr = Rd32(db, e + 16u);
            *len  = Rd16(db, e + 20u);
            *aux  = data + Rd16(db, e + 22u);
            if (!*addr || *aux + *len > DADA_CMD_DB_SIZE) return STATUS_DATA_ERROR;
            return STATUS_SUCCESS;
        }
    }
    return STATUS_NOT_FOUND;
}

static NTSTATUS RpmhXfer(PUCHAR rsc, ULONG addr, ULONG *vals, ULONG count, BOOLEAN write) {
    if (!rsc || !count || count > 3u) return STATUS_INVALID_PARAMETER;
    ULONG major = (Rd32(rsc, 0u) >> 16) & 0xFFu;
    ULONG wait = (major == 3u) ? 0x20u : 0x10u;
    ULONG ctrl = wait + 4u, state = wait + 8u, enable = wait + 12u;
    ULONG msg  = (major == 3u) ? 0x34u : 0x30u;
    ULONG stride = (major == 3u) ? 24u : 20u;

    PLATFORM_LOCK_GUARD guard = {0};
    NTSTATUS st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG slot = MAXULONG;
    for (ULONG i = 0; i < RSC_ACTIVE_TCS; i++) {
        ULONG b = RSC_TCS_OFF + i * RSC_TCS_STRIDE;
        if (!Rd32(rsc, b + ctrl) && !Rd32(rsc, b + enable) && !Rd32(rsc, b + wait) &&
            (Rd32(rsc, b + state) & 1u) && !(Rd32(rsc, RSC_TCS_OFF + 4u) & (1u << i))) {
            slot = i;
            break;
        }
    }
    if (slot == MAXULONG) {
        (VOID)PlatformLockRelease(&guard);
        return STATUS_DEVICE_BUSY;
    }

    ULONG base = RSC_TCS_OFF + slot * RSC_TCS_STRIDE;
    ULONG mask = (1u << count) - 1u;
    ULONG saved_irq = Rd32(rsc, RSC_TCS_OFF);
    Wr32(rsc, RSC_TCS_OFF, saved_irq & ~(1u << slot));

    for (ULONG i = 0; i < count; i++) {
        ULONG off = base + msg + i * stride;
        Wr32(rsc, off, write ? RSC_MSGID_WRITE_ACK : RSC_MSGID_READ_ACK);
        Wr32(rsc, off + 4u, addr + (count == 3u ? (i == 0u ? 0u : i == 1u ? 8u : 4u) : 0u));
        Wr32(rsc, off + 8u, write ? vals[i] : 0u);
    }
    Wr32(rsc, base + wait, mask);
    Wr32(rsc, base + enable, mask);
    Wr32(rsc, base + ctrl, RSC_AMC_ENABLE);
    Wr32(rsc, base + ctrl, RSC_AMC_ENABLE | RSC_AMC_TRIGGER);

    BOOLEAN done = FALSE;
    const ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < deadline) {
        done = TRUE;
        for (ULONG i = 0; i < count; i++) {
            if ((Rd32(rsc, base + msg + 12u + i * stride) & RSC_CMD_DONE) != RSC_CMD_DONE) {
                done = FALSE;
                break;
            }
        }
        if (done && Rd32(rsc, base + state) != 0u) break;
        done = FALSE;
        SleepUs(100u);
    }
    if (done && !write) {
        for (ULONG i = 0; i < count; i++) vals[i] = Rd32(rsc, base + msg + 16u + i * stride);
    }
    Wr32(rsc, base + ctrl, RSC_AMC_ENABLE);
    Wr32(rsc, base + ctrl, 0u);
    Wr32(rsc, base + enable, 0u);
    Wr32(rsc, base + wait, 0u);
    Wr32(rsc, RSC_TCS_OFF + 8u, 1u << slot);
    (VOID)PollReg(rsc, RSC_TCS_OFF + 4u, 1u << slot, 0u, 10000u);
    Wr32(rsc, RSC_TCS_OFF, saved_irq);

    NTSTATUS rel = PlatformLockRelease(&guard);
    return done ? rel : STATUS_IO_TIMEOUT;
}

static NTSTATUS RpmhVoteRailEx(PUCHAR db, PUCHAR rsc, const CHAR *name, ULONG mv_or_lvl, BOOLEAN is_arc,
                               BOOLEAN restore_on_release,
                               ISP_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap)
{
    if (restore_on_release && *vote_cnt >= vote_cap) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = CmdDbLookup(db, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;

    ULONG req_val = mv_or_lvl;
    if (is_arc) {
        if (!len || (len & 1u) || len > 64u) return STATUS_DATA_ERROR;
        ULONG idx = 0;
        for (; idx < len / 2u; idx++) {
            if (Rd16(db, aux + idx * 2u) >= mv_or_lvl) break;
        }
        if (idx == len / 2u) return STATUS_NOT_SUPPORTED;
        req_val = idx;
    }

    ULONG orig[3] = {0, 0, 0};
    ULONG cnt = is_arc ? 1u : 3u;
    st = RpmhXfer(rsc, addr, orig, cnt, FALSE);
    if (!NT_SUCCESS(st)) return st;
    ULONG vals[3] = { (req_val > orig[0]) ? req_val : orig[0], 7u, 1u };
    if (restore_on_release) {
        ISP_RPMH_VOTE *v = &votes[*vote_cnt];
        v->Addr = addr;
        v->Count = cnt;
        for (ULONG i = 0; i < cnt; i++) v->Orig[i] = orig[i];
        (*vote_cnt)++;
    }
    st = RpmhXfer(rsc, addr, vals, cnt, TRUE);
    SleepUs(1000u);
    return st;
}

static NTSTATUS RpmhVoteAcvFloor(PUCHAR db, PUCHAR rsc, ULONG min_bits) {
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = CmdDbLookup(db, "ACV", &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    ULONG orig = 0u;
    st = RpmhXfer(rsc, addr, &orig, 1u, FALSE);
    if (!NT_SUCCESS(st)) return st;
    ULONG val = 0x60000000u | (orig & 0x0FFFFFFFu) | (min_bits & 0x0FFFFFFFu);
    if ((orig & 0x20000000u) && (val & 0x0FFFFFFFu) == (orig & 0x0FFFFFFFu)) return STATUS_SUCCESS;
    return RpmhXfer(rsc, addr, &val, 1u, TRUE);
}

static VOID RpmhRestoreAll(PUCHAR rsc, ISP_RPMH_VOTE *votes, ULONG count) {
    while (count > 0u) {
        count--;
        (VOID)RpmhXfer(rsc, votes[count].Addr, votes[count].Orig, votes[count].Count, TRUE);
    }
}

static VOID TopSaveWr32(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG off, ULONG val) {
    for (ULONG i = 0; i < *cnt; i++) {
        if (saves[i].Base == base && saves[i].Offset == off) {
            Wr32(base, off, val);
            return;
        }
    }
    if (*cnt < cap) {
        saves[*cnt].Base = base;
        saves[*cnt].Offset = off;
        saves[*cnt].Original = Rd32(base, off);
        saves[*cnt].OriginalCfg = 0u;
        saves[*cnt].IsRcg = FALSE;
        (*cnt)++;
    }
    Wr32(base, off, val);
}

static VOID TopRestoreAllRegs(ISP_REG_SAVE *saves, ULONG cnt) {
    while (cnt > 0u) {
        cnt--;
        ISP_REG_SAVE *s = &saves[cnt];
        if (s->IsRcg) {
            /* Park RCG back onto its original clock source (e.g. XO) BEFORE PLL0 is powered down */
            Wr32(s->Base, s->Offset, Rd32(s->Base, s->Offset) | 2u);
            Wr32(s->Base, s->Offset + 4u, s->OriginalCfg);
            Wr32(s->Base, s->Offset, Rd32(s->Base, s->Offset) | 1u);
            (VOID)PollReg(s->Base, s->Offset, 1u, 0u, 10000u);
            Wr32(s->Base, s->Offset, s->Original);
        } else {
            if (gTopPower.Gcc && s->Base == gTopPower.Gcc) {
                PLATFORM_LOCK_GUARD gcc_guard = {0};
                if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
                    Wr32(s->Base, s->Offset, s->Original);
                    (VOID)PlatformLockRelease(&gcc_guard);
                }
            } else {
                Wr32(s->Base, s->Offset, s->Original);
            }
            if ((s->Offset == DADA_CAMCC_TITAN_TOP_GDSC ||
                 s->Offset == DADA_CAMCC_TFE0_GDSC ||
                 s->Offset == DADA_CAMCC_IPE0_GDSC ||
                 s->Offset == DADA_CAMCC_OFE_GDSC) &&
                (s->Original & 3u) == 1u) {
                (VOID)PollReg(s->Base, s->Offset + 4u, 0x8000u, 0x8000u, 20000u);
            }
        }
    }
}

static NTSTATUS EnableBranch(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG off, BOOLEAN forced) {
    ULONG v = Rd32(base, off) | 1u;
    if (forced) v &= ~2u;
    TopSaveWr32(saves, cnt, cap, base, off, v);
    /* Wait for CLK_OFF == 0 or NOC_FSM == 2 (matches qcom-cam/platform.c:99) */
    for (ULONG t = 0u; t < 10000u; t += 10u) {
        ULONG stv = Rd32(base, off);
        if (!(stv & 0x80000000u) || (((stv >> 28) & 7u) == 2u)) {
            return STATUS_SUCCESS;
        }
        SleepUs(10u);
    }
    return forced ? STATUS_IO_TIMEOUT : STATUS_SUCCESS;
}

static NTSTATUS EnableRcg(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG cmd_off, ULONG cfg_val, BOOLEAN clear_force) {
    ULONG orig_cfg = Rd32(base, cmd_off + 4u);
    ULONG orig_cmd = Rd32(base, cmd_off);
    BOOLEAN found = FALSE;
    for (ULONG i = 0; i < *cnt; i++) {
        if (saves[i].Base == base && saves[i].Offset == cmd_off && saves[i].IsRcg) {
            found = TRUE;
            break;
        }
    }
    if (!found && *cnt < cap) {
        saves[*cnt].Base = base;
        saves[*cnt].Offset = cmd_off;
        saves[*cnt].Original = orig_cmd;
        saves[*cnt].OriginalCfg = orig_cfg;
        saves[*cnt].IsRcg = TRUE;
        (*cnt)++;
    }
    Wr32(base, cmd_off + 4u, cfg_val);
    Wr32(base, cmd_off, orig_cmd | 2u);
    Wr32(base, cmd_off, Rd32(base, cmd_off) | 1u);
    NTSTATUS st = PollReg(base, cmd_off, 1u, 0u, 10000u);
    if (NT_SUCCESS(st) && clear_force) Wr32(base, cmd_off, Rd32(base, cmd_off) & ~2u);
    return st;
}

static NTSTATUS EnablePll(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR camcc,
                          ULONG base, ULONG l_val, ULONG alpha_val, ULONG user_val) {
    ULONG mode = Rd32(camcc, base);
    if (mode & 0x80000000u) return STATUS_SUCCESS;
    const struct { ULONG off; ULONG val; } regs[] = {
        { base + 0x10u, 0x00440000u | l_val }, /* CAL_L=0x44, L */
        { base + 0x14u, alpha_val },           /* ALPHA */
        { base + 0x18u, user_val },            /* USER_CTL */
        { base + 0x1Cu, 0x00000002u },         /* USER_CTL_U */
        { base + 0x20u, 0x19660387u },         /* CONFIG_CTL */
        { base + 0x24u, 0x098060A0u },         /* CONFIG_CTL_U */
        { base + 0x28u, 0xB416CB20u },         /* CONFIG_CTL_U1 */
        { base + 0x04u, 0x00000000u },         /* OPMODE standby */
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(regs); i++) {
        TopSaveWr32(saves, cnt, cap, camcc, regs[i].off, regs[i].val);
    }
    TopSaveWr32(saves, cnt, cap, camcc, base + 0x00u, mode | 4u);
    TopSaveWr32(saves, cnt, cap, camcc, base + 0x04u, 1u);
    NTSTATUS st = PollReg(camcc, base + 0x00u, 0x80000000u, 0x80000000u, 10000u);
    if (NT_SUCCESS(st)) {
        TopSaveWr32(saves, cnt, cap, camcc, base + 0x18u, Rd32(camcc, base + 0x18u) | 7u);
        TopSaveWr32(saves, cnt, cap, camcc, base + 0x00u, Rd32(camcc, base + 0x00u) | 1u);
    }
    return st;
}

static NTSTATUS EnablePll0(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR camcc) {
    /* PLL0: L=0x3e, ALPHA=0x8000, USER=0x8400 -> 1200 MHz VCO, 600 MHz PLL0_OUT_EVEN */
    return EnablePll(saves, cnt, cap, camcc, 0x0000u, 0x3Eu, 0x8000u, 0x8400u);
}

static NTSTATUS EnableGdsc(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR camcc, ULONG gdsc_off) {
    if (Rd32(camcc, gdsc_off + 4u) & 0x10000u) return STATUS_SUCCESS;
    TopSaveWr32(saves, cnt, cap, camcc, gdsc_off, (Rd32(camcc, gdsc_off) & ~7u) | 0x800u);
    SleepUs(1u);
    return PollReg(camcc, gdsc_off + 4u, 0x10000u, 0x10000u, 20000u);
}

/* Ref-counted SM8750 camera top power/clock domain (RPMh ARC + GCC gates + CAMCC titan_top_gdsc + PLL0 + CCI/ICP) */
static NTSTATUS RpmhVoteBcmFloor(PUCHAR db, PUCHAR rsc, const CHAR *name,
                                 ULONG min_x, ULONG min_y);

static NTSTATUS TopPowerAcquireLocked(VOID) {
    if (gTopPower.RefCount > 0u) {
        gTopPower.RefCount++;
        return STATUS_SUCCESS;
    }

    gTopPower.Db    = MapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    gTopPower.Rsc   = MapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    gTopPower.Gcc   = MapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, FALSE);
    gTopPower.Camcc = MapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, FALSE);
    gTopPower.VoteCount = 0u;
    gTopPower.SaveCount = 0u;

    if (!gTopPower.Db || !gTopPower.Rsc || !gTopPower.Gcc || !gTopPower.Camcc) {
        if (gTopPower.Camcc) { MmUnmapIoSpace(gTopPower.Camcc, DADA_CAMCC_SIZE); gTopPower.Camcc = NULL; }
        if (gTopPower.Gcc)   { MmUnmapIoSpace(gTopPower.Gcc, DADA_GCC_SIZE);     gTopPower.Gcc = NULL; }
        if (gTopPower.Rsc)   { MmUnmapIoSpace(gTopPower.Rsc, DADA_RSC_DRV2_SIZE); gTopPower.Rsc = NULL; }
        if (gTopPower.Db)    { MmUnmapIoSpace(gTopPower.Db, DADA_CMD_DB_SIZE);   gTopPower.Db = NULL; }
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Do not restore shared RSC_DRV2 ARC/BCM votes to 0/disable on Windows (no PEP driver owns DRV2) */
    static const CHAR *const kArcRails[] = { "cx.lvl", "mx.lvl", "mxc.lvl", "mmcx.lvl" };
    NTSTATUS st = STATUS_SUCCESS;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kArcRails) && NT_SUCCESS(st); i++) {
        st = RpmhVoteRailEx(gTopPower.Db, gTopPower.Rsc, kArcRails[i], 384u, TRUE, FALSE,
                            gTopPower.Votes, &gTopPower.VoteCount, RTL_NUMBER_OF(gTopPower.Votes));
    }

    /* Vote MMNOC/GEMNOC/MC_VIRT/CESTA BCMs (restored from proven m4r14 baseline) + CN1 + ACV (0x6000000F)
     * BEFORE TITAN_TOP_GDSC. Non-lowering and never restored on release. */
    static const struct { const CHAR *name; ULONG min_x; ULONG min_y; } kTopBcms[] = {
        { "MM0", 0x0CF8u, 0x19F1u },
        { "MM1", 0x0353u, 0x06A6u },
        { "SH1", 0x01A0u, 0x0682u },
        { "CN0", 0x0000u, 0x0001u }, /* enable_only */
        { "CN1", 0x0000u, 0x0001u }, /* enable_only (CNOC_SF) */
        { "SH0", 0x0659u, 0x1967u },
        { "MC0", 0x0659u, 0x1967u },
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kTopBcms) && NT_SUCCESS(st); i++) {
        st = RpmhVoteBcmFloor(gTopPower.Db, gTopPower.Rsc, kTopBcms[i].name,
                              kTopBcms[i].min_x, kTopBcms[i].min_y);
    }
    if (NT_SUCCESS(st)) {
        st = RpmhVoteAcvFloor(gTopPower.Db, gTopPower.Rsc, 0x0000000Fu);
        if (NT_SUCCESS(st)) {
            SleepUs(500u);
        }
    }
    if (NT_SUCCESS(st)) {
        static const CHAR *const kDiagBcms[4] = { "MM0", "MM1", "SH1", "ACV" };
        for (ULONG i = 0; i < 4u; i++) {
            ULONG b_addr = 0u, b_aux = 0u, b_len = 0u, b_val = 0u;
            if (NT_SUCCESS(CmdDbLookup(gTopPower.Db, kDiagBcms[i], &b_addr, &b_aux, &b_len)) &&
                NT_SUCCESS(RpmhXfer(gTopPower.Rsc, b_addr, &b_val, 1u, FALSE))) {
                gTopPower.BcmAfter[i] = b_val;
            }
        }
    }

    static const ULONG kGccGates[] = {
        0xA0004u, 0x26004u, 0x26034u, 0x26014u, 0x26024u, 0x2600Cu, 0x26010u, 0x26008u,
    };
    /* Shared HLOS1 SMMU/TCU/QTB GDS + CLK votes (matches e8037c4:838-852):
     * GDS votes report PWR_ON at bit 31 == 1 (NOT CLK_OFF == 0!), and CLK votes report active at (val >> 28) == 0 or 2.
     * Kept enabled on release (never saved to gTopPower.Saves) so shared Apps SMMU/TCU/MMNOC QTB rails stay safe. */
    static const ULONG kVoteGds[4] = {
        0x7D064u, /* gcc_hlos1_vote_all_smmu_mmu_gds */
        0x7D068u, /* gcc_hlos1_vote_mmu_tcu_gds */
        0x7D054u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_sf_gds */
        0x7D050u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf01_gds */
    };
    static const ULONG kVoteClk[4] = {
        0x7D028u, /* gcc_hlos1_vote_all_smmu_mmu_clk */
        0x7D02Cu, /* gcc_hlos1_vote_mmu_tcu_clk */
        0x7D014u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_sf_clk */
        0x7D018u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf01_clk */
    };
    if (NT_SUCCESS(st)) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        st = PlatformGccVoteLockAcquire(&gcc_guard);
        if (NT_SUCCESS(st)) {
            for (ULONG i = 0; i < RTL_NUMBER_OF(kGccGates) && NT_SUCCESS(st); i++) {
                BOOLEAN forced = (kGccGates[i] == 0x26004u || kGccGates[i] == 0x26008u ||
                                  kGccGates[i] == 0x2600Cu || kGccGates[i] == 0x26010u);
                st = EnableBranch(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                                  gTopPower.Gcc, kGccGates[i], forced);
            }
            if (NT_SUCCESS(st)) {
                for (ULONG i = 0; i < RTL_NUMBER_OF(kVoteGds); i++) {
                    Wr32(gTopPower.Gcc, kVoteGds[i], Rd32(gTopPower.Gcc, kVoteGds[i]) | 1u);
                    (VOID)PollReg(gTopPower.Gcc, kVoteGds[i], 0x80000000u, 0x80000000u, 20000u);
                }
                for (ULONG i = 0; i < RTL_NUMBER_OF(kVoteClk); i++) {
                    Wr32(gTopPower.Gcc, kVoteClk[i], Rd32(gTopPower.Gcc, kVoteClk[i]) | 1u);
                    const ULONGLONG c_end = KeQueryInterruptTime() + 200000ULL;
                    for (;;) {
                        ULONG top = Rd32(gTopPower.Gcc, kVoteClk[i]) >> 28;
                        if (top == 0u || top == 2u || KeQueryInterruptTime() >= c_end) break;
                        SleepUs(20u);
                    }
                }
            }
            NTSTATUS rel_st = PlatformLockRelease(&gcc_guard);
            if (NT_SUCCESS(st)) st = rel_st;
        }
    }

    static const ULONG kCamCritical[] = { 0x113C4u, 0x113C0u, 0x1137Cu, 0x11398u };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kCamCritical) && NT_SUCCESS(st); i++) {
        st = EnableBranch(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                          gTopPower.Camcc, kCamCritical[i], FALSE);
    }

    if (NT_SUCCESS(st) && !(Rd32(gTopPower.Camcc, DADA_CAMCC_TITAN_TOP_GDSC + 4u) & 0x10000u)) {
        TopSaveWr32(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                    gTopPower.Camcc, DADA_CAMCC_TITAN_TOP_GDSC,
                    (Rd32(gTopPower.Camcc, DADA_CAMCC_TITAN_TOP_GDSC) & ~7u) | 0x800u);
        SleepUs(1u);
        st = PollReg(gTopPower.Camcc, DADA_CAMCC_TITAN_TOP_GDSC + 4u, 0x10000u, 0x10000u, 20000u);
    }

    /* Lock CAM_CC_PLL0 (1200 MHz main, 600 MHz even) and configure AHB/CCI/ICP RCGs (verified camcc-sm8750.c) */
    if (NT_SUCCESS(st)) {
        st = EnablePll0(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves), gTopPower.Camcc);
    }

    static const struct { ULONG rcg; ULONG cfg; } kCamRcgs[] = {
        { 0x10100u, 0x10020Eu }, /* cam_cc_slow_ahb_clk_src       = 80 MHz */
        { 0x100DCu, 0x100203u }, /* cam_cc_fast_ahb_clk_src       = 300 MHz */
        { 0x100A4u, 0x100103u }, /* cam_cc_camnoc_rt_axi_clk_src  = 600 MHz (PLL0_MAIN 1200 / 2) */
        { 0x1126Cu, 0x10021Fu }, /* cam_cc_cci_0_clk_src          = 37.5 MHz */
        { 0x11288u, 0x10021Fu }, /* cam_cc_cci_1_clk_src          = 37.5 MHz */
        { 0x11214u, 0x100201u }, /* cam_cc_icp_0_clk_src          = 600 MHz (PLL0_EVEN 600 / 1) */
        { 0x1123Cu, 0x100201u }, /* cam_cc_icp_1_clk_src          = 600 MHz (PLL0_EVEN 600 / 1) */
        { 0x11364u, 0x100001u }, /* cam_cc_sleep/xo ref */
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kCamRcgs) && NT_SUCCESS(st); i++) {
        st = EnableRcg(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                       gTopPower.Camcc, kCamRcgs[i].rcg, kCamRcgs[i].cfg, TRUE);
    }

    /* Enable CAMCC core AHB, CCI0/1, ICP0/1 core + AHB branches (matches 1f63d49 & SM8750 DT clock-names) */
    static const ULONG kCamBranches[] = {
        0x11348u, /* cam_cc_debug_xo */
        0x113ACu, 0x1139Cu, 0x11360u, 0x11320u, 0x11324u,
        0x11284u, /* cam_cc_cci_0_clk */
        0x112A0u, /* cam_cc_cci_1_clk */
        0x11264u, /* cam_cc_icp_0_ahb_clk */
        0x1122Cu, /* cam_cc_icp_0_clk */
        0x11268u, /* cam_cc_icp_1_ahb_clk */
        0x11254u, /* cam_cc_icp_1_clk */
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kCamBranches) && NT_SUCCESS(st); i++) {
        st = EnableBranch(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                          gTopPower.Camcc, kCamBranches[i], FALSE);
    }

    if (!NT_SUCCESS(st)) {
        TopRestoreAllRegs(gTopPower.Saves, gTopPower.SaveCount);
        RpmhRestoreAll(gTopPower.Rsc, gTopPower.Votes, gTopPower.VoteCount);
        MmUnmapIoSpace(gTopPower.Camcc, DADA_CAMCC_SIZE); gTopPower.Camcc = NULL;
        MmUnmapIoSpace(gTopPower.Gcc, DADA_GCC_SIZE);     gTopPower.Gcc = NULL;
        MmUnmapIoSpace(gTopPower.Rsc, DADA_RSC_DRV2_SIZE); gTopPower.Rsc = NULL;
        MmUnmapIoSpace(gTopPower.Db, DADA_CMD_DB_SIZE);   gTopPower.Db = NULL;
        gTopPower.VoteCount = 0u;
        gTopPower.SaveCount = 0u;
        return st;
    }

    gTopPower.RefCount = 1u;
    return STATUS_SUCCESS;
}

static VOID TopPowerReleaseLocked(VOID) {
    if (gTopPower.RefCount == 0u) return;
    gTopPower.RefCount--;
    if (gTopPower.RefCount > 0u) return;

    TopRestoreAllRegs(gTopPower.Saves, gTopPower.SaveCount);
    if (gTopPower.Rsc) RpmhRestoreAll(gTopPower.Rsc, gTopPower.Votes, gTopPower.VoteCount);
    if (gTopPower.Camcc) { MmUnmapIoSpace(gTopPower.Camcc, DADA_CAMCC_SIZE); gTopPower.Camcc = NULL; }
    if (gTopPower.Gcc)   { MmUnmapIoSpace(gTopPower.Gcc, DADA_GCC_SIZE);     gTopPower.Gcc = NULL; }
    if (gTopPower.Rsc)   { MmUnmapIoSpace(gTopPower.Rsc, DADA_RSC_DRV2_SIZE); gTopPower.Rsc = NULL; }
    if (gTopPower.Db)    { MmUnmapIoSpace(gTopPower.Db, DADA_CMD_DB_SIZE);   gTopPower.Db = NULL; }
    gTopPower.VoteCount = 0u;
    gTopPower.SaveCount = 0u;
}

/* ---- SM8750 Camera Bus (BCM + CAM_CRM + CPAS + CAMNOC AXI + dada-touch SMMU broker) ---- */
static NTSTATUS RpmhVoteBcmFloor(PUCHAR db, PUCHAR rsc, const CHAR *name,
                                 ULONG min_x, ULONG min_y)
{
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = CmdDbLookup(db, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    if (((addr >> 16) & 7u) != 5u || len < 8u || (aux & 3u)) return STATUS_DEVICE_CONFIGURATION_ERROR;

    ULONG orig = 0u;
    st = RpmhXfer(rsc, addr, &orig, 1u, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG orig_x = (orig >> 14) & 0x3FFFu;
    ULONG orig_y = orig & 0x3FFFu;
    ULONG new_x = (min_x > orig_x) ? min_x : orig_x;
    ULONG new_y = (min_y > orig_y) ? min_y : orig_y;
    if ((orig & 0x20000000u) && new_x == orig_x && new_y == orig_y) return STATUS_SUCCESS;

    /* R5 invariant: never restore/disable shared RSC_DRV2 BCM votes on release */
    ULONG val = 0x60000000u | ((new_x & 0x3FFFu) << 14) | (new_y & 0x3FFFu);
    return RpmhXfer(rsc, addr, &val, 1u, TRUE);
}

static NTSTATUS CrmWriteStates(PUCHAR crm, ULONG off, const ULONG vals[2]) {
    for (ULONG i = 0; i < 2u; i++) {
        Wr32(crm, off + 4u + i * 4u, vals[i]);
        NTSTATUS st = PollReg(crm, off + 4u + i * 4u, 0x3FFFFFFFu, vals[i] & 0x3FFFFFFFu, 1000u);
        if (!NT_SUCCESS(st)) return st;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CrmTransfer(PUCHAR crm, ULONG off, ULONG val) {
    ULONG irq = (off == 0x21Cu) ? 0x24Cu : (off + 0x10u);
    Wr32(crm, irq + 4u, 1u);
    NTSTATUS st = PollReg(crm, irq, 1u, 0u, 1000u);
    if (!NT_SUCCESS(st)) return st;
    Wr32(crm, off, val);
    st = PollReg(crm, irq, 1u, 1u, 100000u);
    if (NT_SUCCESS(st)) Wr32(crm, irq + 4u, 1u);
    return st;
}

/* Standalone \Device\DadaSmmu generic map-streams (0x00222604), isolated CB (0x00222610),
 * Stage-1 whitelist (0x00222614), and dual-CB fault query (0x00222618) ABIs */
#define ISP_SMMU_MAP_STREAMS_IOCTL      0x00222604u
#define ISP_SMMU_MAP_ISOLATED_IOCTL     0x00222610u
#define DADA_SMMU_SET_STAGE1_IOCTL      0x00222614u
#define DADA_SMMU_QUERY_CB_FAULT_IOCTL  0x00222618u
#define ISP_SMMU_MAX_REQ_STREAMS        4u

#define DADA_SMMU_STAGE1_MAX_RANGES     32u
#define DADA_SMMU_STAGE1_ATTR_WBWA      0u
#define DADA_SMMU_STAGE1_ATTR_NC        1u
#define DADA_SMMU_STAGE1_FLAG_ENABLE       0x00000001u
#define DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G  0x00000002u
#define DADA_SMMU_STAGE1_FLAG_SINKHOLE     0x00000004u

static VOID StreamCacheCleanInvalidate(_In_opt_ PVOID va, _In_ ULONG bytes);

typedef struct _ISP_SMMU_STAGE1_RANGE {
    UINT64 PhysAddr;
    UINT64 SizeBytes;
    UINT32 AttrIdx;
    UINT32 Reserved;
} ISP_SMMU_STAGE1_RANGE;

typedef struct _ISP_SMMU_STAGE1_REQ {
    UINT32 Version;
    UINT32 CbIndex;
    UINT32 Actlr;
    UINT32 Flags;
    UINT32 DefaultAttrIdx;
    UINT32 RangeCount;
    ISP_SMMU_STAGE1_RANGE Ranges[DADA_SMMU_STAGE1_MAX_RANGES];
} ISP_SMMU_STAGE1_REQ;

typedef struct _ISP_SMMU_STAGE1_REPLY {
    UINT32 Version;
    UINT32 CbIndex;
    UINT64 Ttbr0Phys;
    UINT32 SctlrReadback;
    UINT32 ActlrReadback;
    UINT32 TcrReadback;
    UINT32 Tcr2Readback;
    UINT32 MappedBlockCount;
    UINT32 Reserved;
} ISP_SMMU_STAGE1_REPLY;

typedef struct _ISP_SMMU_CB_FAULT_REQ {
    UINT32 Version;
    UINT32 CbIndex;
    UINT32 Flags;
    UINT32 Reserved;
} ISP_SMMU_CB_FAULT_REQ;

typedef struct _ISP_SMMU_CB_FAULT_REPLY {
    UINT32 Version;
    UINT32 CbIndex;
    UINT32 Sctlr;
    UINT32 Actlr;
    UINT32 Fsr;
    UINT32 Fsynr0;
    UINT64 Far;
    UINT32 Gfsr;
    UINT32 Gfsynr0;
    UINT64 Gfar;
    UINT32 OverlappingSmrCount;
    UINT32 Reserved;
} ISP_SMMU_CB_FAULT_REPLY;

_Static_assert(sizeof(ISP_SMMU_STAGE1_RANGE) == 24u, "ISP_SMMU_STAGE1_RANGE ABI mismatch");
_Static_assert(sizeof(ISP_SMMU_STAGE1_REQ) == 792u, "ISP_SMMU_STAGE1_REQ ABI mismatch");
_Static_assert(sizeof(ISP_SMMU_STAGE1_REPLY) == 40u, "ISP_SMMU_STAGE1_REPLY ABI mismatch");
_Static_assert(sizeof(ISP_SMMU_CB_FAULT_REQ) == 16u, "ISP_SMMU_CB_FAULT_REQ ABI mismatch");
_Static_assert(sizeof(ISP_SMMU_CB_FAULT_REPLY) == 56u, "ISP_SMMU_CB_FAULT_REPLY ABI mismatch");

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t client_tag;
    uint32_t count;
    uint32_t ids[ISP_SMMU_MAX_REQ_STREAMS];
    uint32_t masks[ISP_SMMU_MAX_REQ_STREAMS];
} ISP_SMMU_MAP_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t client_tag;
    uint32_t count;
    uint32_t ids[ISP_SMMU_MAX_REQ_STREAMS];
    uint32_t masks[ISP_SMMU_MAX_REQ_STREAMS];
    uint32_t actlr;
    uint32_t sctlr;
} ISP_SMMU_ISOLATED_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    DSS_SNAPSHOT snapshot;
    uint32_t count;
    uint32_t s2cr;
    uint32_t route_reason;
    uint32_t slots[ISP_SMMU_MAX_REQ_STREAMS];
    uint32_t smrs[ISP_SMMU_MAX_REQ_STREAMS];
} ISP_SMMU_MAP_REPLY;

_Static_assert(sizeof(ISP_SMMU_ISOLATED_REQ) == 56u, "ISP_SMMU_ISOLATED_REQ ABI mismatch");
_Static_assert(sizeof(ISP_SMMU_MAP_REPLY) == 188u, "ISP_SMMU_MAP_REPLY ABI mismatch");

static NTSTATUS SendSmmuMapBatch(WDFIOTARGET target, uint32_t tag, uint32_t count,
                                 const uint32_t *ids, const uint32_t *masks) {
    ISP_SMMU_MAP_REQ req;
    ISP_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    req.size = sizeof(req);
    req.version = DADA_SMMU_BROKER_VERSION;
    req.client_tag = tag;
    req.count = count;
    for (uint32_t i = 0; i < count && i < ISP_SMMU_MAX_REQ_STREAMS; i++) {
        req.ids[i] = ids[i];
        req.masks[i] = masks[i];
    }
    WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
    WDF_REQUEST_SEND_OPTIONS opts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(1000));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(target, NULL, ISP_SMMU_MAP_STREAMS_IOCTL,
                                                    &in_desc, &out_desc, &opts, NULL);
    if (NT_SUCCESS(st) && rep.route_reason != DSB_OK) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    return st;
}

#ifdef DADA_ISP_ENABLE_ISOLATED_CB
static NTSTATUS SendSmmuMapIsolated(WDFIOTARGET target, uint32_t tag, uint32_t count,
                                    const uint32_t *ids, const uint32_t *masks,
                                    uint32_t actlr, uint32_t sctlr, uint32_t *out_s2cr) {
    ISP_SMMU_ISOLATED_REQ req;
    ISP_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    if (out_s2cr) *out_s2cr = MAXULONG;
    req.size = sizeof(req);
    req.version = DADA_SMMU_BROKER_VERSION;
    req.client_tag = tag;
    req.count = count;
    for (uint32_t i = 0; i < count && i < ISP_SMMU_MAX_REQ_STREAMS; i++) {
        req.ids[i] = ids[i];
        req.masks[i] = masks[i];
    }
    req.actlr = actlr;
    req.sctlr = sctlr;
    WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
    WDF_REQUEST_SEND_OPTIONS opts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(1000));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(target, NULL, ISP_SMMU_MAP_ISOLATED_IOCTL,
                                                    &in_desc, &out_desc, &opts, NULL);
    if (NT_SUCCESS(st)) {
        if (out_s2cr) *out_s2cr = rep.s2cr;
        if (rep.route_reason != DSB_OK) {
            st = (rep.route_reason == DSB_NO_SLOT) ? STATUS_NOT_FOUND : STATUS_DEVICE_CONFIGURATION_ERROR;
        }
    }
    return st;
}
#endif

static NTSTATUS SendSmmuQueryCbFault(WDFIOTARGET target, ULONG cb_index, BOOLEAN clear_fsr,
                                     _Out_opt_ ISP_SMMU_CB_FAULT_REPLY *out_rep) {
    if (out_rep) RtlZeroMemory(out_rep, sizeof(*out_rep));
    ISP_SMMU_CB_FAULT_REQ req;
    ISP_SMMU_CB_FAULT_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    req.Version = 1u;
    req.CbIndex = cb_index;
    req.Flags = clear_fsr ? 1u : 0u;

    WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
    WDF_REQUEST_SEND_OPTIONS opts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_QUERY_CB_FAULT_IOCTL,
                                                    &in_desc, &out_desc, &opts, NULL);
    if (NT_SUCCESS(st) && out_rep) {
        *out_rep = rep;
    }
    return st;
}

static NTSTATUS SmmuOpenDadaSmmuTarget(_Out_ WDFIOTARGET *out_target) {
    *out_target = NULL;
    if (!gIspDevice) return STATUS_DEVICE_NOT_READY;
    WDFIOTARGET target = NULL;
    NTSTATUS st = WdfIoTargetCreate(gIspDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(st)) return st;
    DECLARE_CONST_UNICODE_STRING(smmu_name, L"\\Device\\DadaSmmu");
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&smmu_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    st = WdfIoTargetOpen(target, &open_params);
    if (!NT_SUCCESS(st)) {
        WdfObjectDelete(target);
        return st;
    }
    *out_target = target;
    return STATUS_SUCCESS;
}

static NTSTATUS SmmuQueryDualCbFaults(BOOLEAN clear_fsr,
                                      _Out_ ISP_SMMU_CB_FAULT_REPLY *out_cb0,
                                      _Out_ ISP_SMMU_CB_FAULT_REPLY *out_cb1) {
    RtlZeroMemory(out_cb0, sizeof(*out_cb0));
    RtlZeroMemory(out_cb1, sizeof(*out_cb1));
    if (!gIcpBus.SmmuReady || gIcpBus.SmmuCb0 < 8u || gIcpBus.SmmuCb1 < 8u) return STATUS_NOT_SUPPORTED;
    WDFIOTARGET target = NULL;
    NTSTATUS st = SmmuOpenDadaSmmuTarget(&target);
    if (!NT_SUCCESS(st)) return st;

    const ULONG cb0 = gIcpBus.SmmuCb0;
    const ULONG cb1 = gIcpBus.SmmuCb1;
    NTSTATUS st0 = SendSmmuQueryCbFault(target, cb0, clear_fsr, out_cb0);
    NTSTATUS st1 = SendSmmuQueryCbFault(target, cb1, clear_fsr, out_cb1);
    WdfIoTargetClose(target);
    WdfObjectDelete(target);
    return NT_SUCCESS(st0) ? st1 : st0;
}

static NTSTATUS SendSmmuSetRoute(WDFIOTARGET target, uint32_t sid, uint32_t s2cr, uint32_t *out_reason) {
    DADA_SMMU_ROUTE_REQ req;
    DADA_SMMU_ROUTE_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    req.size = sizeof(req);
    req.version = DADA_SMMU_BROKER_VERSION;
    req.sid = sid;
    req.s2cr = s2cr;
    WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
    WDF_REQUEST_SEND_OPTIONS opts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_SET_ROUTE_IOCTL,
                                                    &in_desc, &out_desc, &opts, NULL);
    if (out_reason) *out_reason = rep.route_reason;
    if (NT_SUCCESS(st) && rep.route_reason != DSB_OK) {
        DbgPrint("dada_isp: DadaSmmuSetRoute sid=0x%04x s2cr=0x%08x failed reason=%u\n",
                 sid, s2cr, rep.route_reason);
        st = (rep.route_reason == DSB_NO_SLOT) ? STATUS_NOT_FOUND : STATUS_DEVICE_CONFIGURATION_ERROR;
    } else if (!NT_SUCCESS(st)) {
        DbgPrint("dada_isp: DadaSmmuSetRoute sid=0x%04x ioctl=0x%08x reason=%u\n",
                 sid, (ULONG)st, rep.route_reason);
    }
    return st;
}

static NTSTATUS EnsureSmmuCameraConfigured(VOID) {
    if (gIcpBus.SmmuReady) return STATUS_SUCCESS;
    if (!gIspDevice) return STATUS_DEVICE_NOT_READY;

    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(gIspDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) return status;

    /* Prefer standalone \Device\DadaSmmu service (night/dada-fix); fall back to legacy \Device\DadaTouchDiag. */
    DECLARE_CONST_UNICODE_STRING(smmu_name, L"\\Device\\DadaSmmu");
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&smmu_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    if (NT_SUCCESS(status)) {
        /* dada.dtb /soc/apps-smmu@15000000 camera/NRT SIDs:
         * Group 0 ("CAM0"): 0x1820 (ICP0), 0x1800/0xC0 (IPE/NRT), 0x1980 (ICP1), 0x1C00 (IFE/TFE)
         * Group 1 ("CAM1"): 0x1860 (CDM), 0x18A0 (JPEG), 0x18E0 (OFE/NRT engine).
         * Route via proven \Device\DadaSmmu SendSmmuMapBatch (matching WLAN/Audio/FastRPC/IPA/Touch and
         * UEFI/QHEE-initialized emulated-bypass CB0). Isolated CB63/CB62 (M=0 SCTLR=0x100) triggered
         * immediate SoC resets on live TFE0 (0x1C00) and IPE0 (0x1800) DMA in Run-5/Run-6. */
        static const uint32_t ids0[4]   = { 0x1820u, 0x1800u, 0x1980u, 0x1C00u };
        static const uint32_t masks0[4] = { 0x0000u, 0x00C0u, 0x0000u, 0x0000u };
        static const uint32_t ids1[3]   = { 0x1860u, 0x18A0u, 0x18E0u };
        static const uint32_t masks1[3] = { 0x0000u, 0x0000u, 0x0000u };
#ifdef DADA_ISP_ENABLE_ISOLATED_CB
        uint32_t s2cr0 = MAXULONG, s2cr1 = MAXULONG;
        status = SendSmmuMapIsolated(target, 0x304D4143u /* "CAM0" */, 4u, ids0, masks0,
                                     0x00000001u, 0x00000100u, &s2cr0);
        if (NT_SUCCESS(status)) {
            status = SendSmmuMapIsolated(target, 0x314D4143u /* "CAM1" */, 3u, ids1, masks1,
                                         0x00000103u, 0x00000100u, &s2cr1);
            if (NT_SUCCESS(status)) {
                gIcpBus.SmmuCb0 = (s2cr0 & 0xFFu) ? (s2cr0 & 0xFFu) : 63u;
                gIcpBus.SmmuCb1 = (s2cr1 & 0xFFu) ? (s2cr1 & 0xFFu) : 62u;
                gIcpBus.SmmuStage1Supported = FALSE;
                gIcpBus.SmmuSinkholeActive = FALSE;
            }
        }
#else
        status = SendSmmuMapBatch(target, 0x304D4143u /* "CAM0" */, 4u, ids0, masks0);
        if (NT_SUCCESS(status)) {
            status = SendSmmuMapBatch(target, 0x314D4143u /* "CAM1" */, 3u, ids1, masks1);
        }
        if (NT_SUCCESS(status)) {
            gIcpBus.SmmuCb0 = 0u;
            gIcpBus.SmmuCb1 = 0u;
            gIcpBus.SmmuStage1Supported = FALSE;
            gIcpBus.SmmuSinkholeActive = FALSE;
        }
#endif
        if (NT_SUCCESS(status)) {
            gIcpBus.SmmuReady = TRUE;
        }
        WdfIoTargetClose(target);
        WdfObjectDelete(target);
        return status;
    }

    DECLARE_CONST_UNICODE_STRING(touch_name, L"\\Device\\DadaTouchDiag");
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&touch_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    if (NT_SUCCESS(status)) {
        DSB_REQUEST req = { sizeof(req), DADA_SMMU_BROKER_VERSION };
        DSB_CAMERA_REPLY rep;
        RtlZeroMemory(&rep, sizeof(rep));
        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));
        status = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_CAMERA_IOCTL, &in_desc, &out_desc, &opts, NULL);
        if (NT_SUCCESS(status) && rep.route_reason == DSB_OK) {
            /* Legacy DADA_SMMU_CAMERA_IOCTL covers 6 base SIDs; also route OFE SID 0x18E0 using
             * the verified emulated-bypass CB (rep.s2cr), never raw S2CR BYPASS (0x00010000). */
            uint32_t ofe_reason = DSB_OK;
            status = SendSmmuSetRoute(target, 0x18E0u, rep.s2cr, &ofe_reason);
            if (NT_SUCCESS(status)) {
                gIcpBus.SmmuReady = TRUE;
            }
        } else if (NT_SUCCESS(status)) {
            status = (rep.route_reason == DSB_NO_SLOT) ? STATUS_NOT_FOUND : STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return status;
}

static BOOLEAN gQup2SmmuReady = FALSE;

NTSTATUS DadaIspSmmuMapQup2Gpi(VOID) {
    if (gQup2SmmuReady) return STATUS_SUCCESS;
    if (!gIspDevice) return STATUS_DEVICE_NOT_READY;

    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(gIspDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) return status;

    DECLARE_CONST_UNICODE_STRING(smmu_name, L"\\Device\\DadaSmmu");
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&smmu_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    if (NT_SUCCESS(status)) {
        /* dada.dtb: qcom,gpi-dma@800000 SID=0x436, qcom,qupv3_2_geni_se@8c0000 SID=0x423 */
        static const uint32_t ids[2]   = { 0x0436u, 0x0423u };
        static const uint32_t masks[2] = { 0x0000u, 0x0000u };
        status = SendSmmuMapBatch(target, 0x32505551u /* "QUP2" */, 2u, ids, masks);
        if (NT_SUCCESS(status)) {
            gQup2SmmuReady = TRUE;
        }
        WdfIoTargetClose(target);
        WdfObjectDelete(target);
        return status;
    }

    /* Fall back to \Device\DadaTouchDiag DADA_SMMU_SET_ROUTE_IOCTL for QUPv3_2 GPI SIDs (existing SMRs only) */
    DECLARE_CONST_UNICODE_STRING(touch_name, L"\\Device\\DadaTouchDiag");
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&touch_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    if (NT_SUCCESS(status)) {
        uint32_t reason_gpi = DSB_OK;
        uint32_t reason_se  = DSB_OK;
        status = SendSmmuSetRoute(target, 0x0436u, 0x00010000u, &reason_gpi);
        if (NT_SUCCESS(status)) {
            status = SendSmmuSetRoute(target, 0x0423u, 0x00010000u, &reason_se);
        }
        if (NT_SUCCESS(status)) {
            gQup2SmmuReady = TRUE;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return status;
}

#ifdef DADA_ISP_ENABLE_TBU_ATOS
static __forceinline ULONGLONG Rd64(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG64((volatile ULONGLONG *)(base + off));
}

static __forceinline VOID Wr64(PUCHAR base, ULONG off, ULONGLONG val) {
    WRITE_REGISTER_ULONG64((volatile ULONGLONG *)(base + off), val);
    KeMemoryBarrier();
}

static NTSTATUS TbuWait64(PUCHAR base, ULONG off, ULONGLONG mask, ULONGLONG expected) {
    const ULONGLONG deadline = KeQueryInterruptTime() + 10000ULL; /* 1 ms in 100ns units */
    for (;;) {
        if ((Rd64(base, off) & mask) == expected) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        SleepUs(1u);
    }
}

static NTSTATUS TbuTranslateAccess(PUCHAR base, ULONG sid, ULONGLONG address, ULONG attributes, ULONGLONG sample[8]) {
    RtlZeroMemory(sample, 8u * sizeof(*sample));
    if (!(((sid & ~0x3FFu) == 0x1800u && attributes == 0x408u) || (sid == 0x1C00u && attributes == 0x409u)) ||
        address == 0ULL || (address & 4095ULL) != 0ULL || address > 0xFFFFF000ULL) {
        return STATUS_INVALID_PARAMETER;
    }
    sample[0] = Rd64(base, 0x410u);
    sample[1] = Rd64(base, 0x418u);
    sample[2] = Rd64(base, 0x450u);
    sample[3] = Rd64(base, 0x458u);
    if (((sample[0] | sample[1]) & 1ULL) || Rd64(base, 0x448u) || (sample[2] & 1ULL) ||
        Rd64(base, 0xC10u) || Rd64(base, 0xC20u)) {
        return STATUS_DEVICE_BUSY;
    }
    ULONGLONG original[3];
    for (ULONG i = 0u; i < 3u; i++) {
        original[i] = Rd64(base, 0x430u + i * 8u);
    }
    Wr64(base, 0x410u, sample[0] | 1ULL);
    NTSTATUS status = TbuWait64(base, 0x418u, 1ULL, 1ULL);
    if (NT_SUCCESS(status)) {
        Wr64(base, 0x430u, (ULONGLONG)(sid & 0x3FFu));
        Wr64(base, 0x438u, (ULONGLONG)attributes);
        Wr64(base, 0x440u, address);
        Wr64(base, 0x448u, 1ULL);
        const ULONGLONG deadline = KeQueryInterruptTime() + 10000ULL;
        status = STATUS_IO_TIMEOUT;
        for (;;) {
            sample[4] = Rd64(base, 0x450u);
            sample[5] = Rd64(base, 0x458u);
            if (sample[5] & 1ULL) {
                status = STATUS_DATA_ERROR;
                break;
            }
            if (sample[4] & 1ULL) {
                status = ((sample[5] >> 12) == address) ? STATUS_SUCCESS : STATUS_DATA_ERROR;
                break;
            }
            if (KeQueryInterruptTime() >= deadline) break;
            SleepUs(1u);
        }
        Wr64(base, 0x448u, 0ULL);
        sample[6] = Rd64(base, 0x448u);
        if (sample[6]) {
            sample[7] = Rd64(base, 0x418u);
            return STATUS_DEVICE_BUSY;
        }
        for (ULONG i = 0u; i < 3u; i++) {
            Wr64(base, 0x430u + i * 8u, original[i]);
        }
    }
    Wr64(base, 0x410u, sample[0]);
    NTSTATUS resumed = TbuWait64(base, 0x418u, 1ULL, 0ULL);
    sample[7] = Rd64(base, 0x418u);
    return NT_SUCCESS(resumed) ? status : STATUS_DEVICE_BUSY;
}
#endif

static VOID IcpBusReleaseLocked(VOID);

/* gPowerLock serializes snapshots, resume and last-user teardown.
 * Bit i corresponds to table entry i. No reads with the NRT channel shut. */
static ULONG NrtMismatchLocked(const DADA_TITAN_REG *regs, ULONG count) {
    ULONG mismatch = 0u;
    for (ULONG i = 0; i < count; i++) {
        if (Rd32(gIcpBus.CamnocNrt, regs[i].Offset) != regs[i].Value)
            mismatch |= 1u << i;
    }
    return mismatch;
}

static BOOLEAN NrtOpenLocked(VOID) {
    return gIcpBus.CamnocNrt && gIcpBus.Cpas && gIcpBus.CpasBusOn &&
           (Rd32(gIcpBus.Cpas, 0xF8u) & 1u);
}

static NTSTATUS IcpBusAcquireLocked(VOID) {
    if (gIcpBus.RefCount > 0u) {
        gIcpBus.RefCount++;
        return STATUS_SUCCESS;
    }

    NTSTATUS st = TopPowerAcquireLocked();
    if (!NT_SUCCESS(st)) return st;
    gIcpBus.TopAcquired = TRUE;
    gIcpBus.BcmVoteCount = 0u;
    gIcpBus.BusSaveCount = 0u;
    gIcpBus.CrmCfgSaveCount = 0u;
    gIcpBus.MnocSaveCount = 0u;
    gIcpBus.CamnocSaveCount = 0u;
    gIcpBus.CrmOwned = FALSE;
    gIcpBus.CpasBusOn = FALSE;
    gIcpBus.CrmPerfMask = 0u;
    gIcpBus.SfTbuStatus = STATUS_NOT_SUPPORTED;
    gIcpBus.OfeTbuStatus = STATUS_NOT_SUPPORTED;
    gIcpBus.IpeTbuStatus = STATUS_NOT_SUPPORTED;
    gIcpBus.HfTbuStatus = STATUS_NOT_SUPPORTED;
    RtlZeroMemory(gIcpBus.SfTbuSample, sizeof(gIcpBus.SfTbuSample));
    RtlZeroMemory(gIcpBus.HfTbuSample, sizeof(gIcpBus.HfTbuSample));

    /* 1. Request Apps SMMU camera/ICP identity bypass routes from single owner dada-smmu/dada-touch */
    st = EnsureSmmuCameraConfigured();
    if (!NT_SUCCESS(st)) goto fail;

    /* 2. BCM interconnects already voted in TopPowerAcquire() prior to TITAN_TOP_GDSC */

    /* 3. Map CAM_CRM (0x0ADCB000), CPAS (0x0AC04000), MNOC (0x01780000) & CAMNOC_NRT (0x0AC62000) */
    gIcpBus.Crm       = MapMmio(DADA_CAM_CRM_PHYS, DADA_CAM_CRM_SIZE, FALSE);
    gIcpBus.Cpas      = MapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, FALSE);
    gIcpBus.Mnoc      = MapMmio(DADA_MNOC_PHYS, DADA_MNOC_SIZE, FALSE);
    gIcpBus.CamnocNrt = MapMmio(DADA_CAMNOC_NRT_PHYS, DADA_CAMNOC_NRT_SIZE, FALSE);
    if (!gIcpBus.Crm || !gIcpBus.Cpas || !gIcpBus.Mnoc || !gIcpBus.CamnocNrt) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    /* 4. CAM_CRM bring-up (matches qcom-cam/cpas.c CamCrmOn) */
    PUCHAR crm = gIcpBus.Crm;
    if ((Rd32(crm, 0x4D00u) >> 16) != 2u || !(Rd32(crm, 0x4D0Cu) & 1u)) {
        st = STATUS_REVISION_MISMATCH;
        goto fail;
    }
    ULONG hw_cnt = (Rd32(crm, 0x4D04u) >> 16) & 15u;
    if (hw_cnt != 3u) { st = STATUS_REVISION_MISMATCH; goto fail; }
    for (ULONG i = 0; i < hw_cnt; i++) {
        ULONG off = 0xE4u + i * 0x29Cu;
        TopSaveWr32(gIcpBus.CrmCfgSaves, &gIcpBus.CrmCfgSaveCount, RTL_NUMBER_OF(gIcpBus.CrmCfgSaves),
                    crm, off, Rd32(crm, off) | 1u);
    }
    gIcpBus.CrmOriginal   = Rd32(crm, 0x21Cu);
    gIcpBus.CrmBwStates[0] = Rd32(crm, 0x220u);
    gIcpBus.CrmBwStates[1] = Rd32(crm, 0x224u);
    gIcpBus.CrmOwned = TRUE;

    st = CrmTransfer(crm, 0x21Cu, 400u | 0xE0000000u);
    if (NT_SUCCESS(st)) {
        const ULONG bw[2] = { 0xE0000190u, 0xE0000190u };
        st = CrmWriteStates(crm, 0x21Cu, bw);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(kPerfDomains) && NT_SUCCESS(st); i++) {
        ULONG dom = kPerfDomains[i];
        ULONG off = 0x11Cu + dom * 0x20u;
        gIcpBus.CrmPerfOriginal[i]  = Rd32(crm, off) & 7u;
        gIcpBus.CrmPerfStates[i][0] = Rd32(crm, off + 4u) & 7u;
        gIcpBus.CrmPerfStates[i][1] = Rd32(crm, off + 8u) & 7u;
        gIcpBus.CrmPerfMask |= (1u << i);
        ULONG perf = (gIcpBus.CrmPerfOriginal[i] >= 1u) ? gIcpBus.CrmPerfOriginal[i] : 1u;
        st = CrmTransfer(crm, off, perf);
        if (NT_SUCCESS(st)) {
            ULONG states[2] = { perf, perf };
            st = CrmWriteStates(crm, off, states);
        }
    }
    if (!NT_SUCCESS(st)) goto fail;

    /* 5. Enable CAMNOC RT + NRT AXI branches (matches 1f63d49 non-resetting baseline) and release CPAS Q-channel. */
    st = EnableBranch(gIcpBus.CamnocSaves, &gIcpBus.CamnocSaveCount, RTL_NUMBER_OF(gIcpBus.CamnocSaves),
                      gTopPower.Camcc, 0x11300u, FALSE);
    if (NT_SUCCESS(st)) {
        st = EnableBranch(gIcpBus.CamnocSaves, &gIcpBus.CamnocSaveCount, RTL_NUMBER_OF(gIcpBus.CamnocSaves),
                          gTopPower.Camcc, 0x11310u, FALSE);
    }
    if (!NT_SUCCESS(st)) goto fail;

    PUCHAR cpas = gIcpBus.Cpas;
    Wr32(cpas, 0xECu, 0u);
    Wr32(cpas, 0xF4u, 0u);
    gIcpBus.CpasBusOn = TRUE;
    (VOID)PollReg(cpas, 0xF0u, 1u, 0u, 20000u);
    (VOID)PollReg(cpas, 0xF8u, 1u, 0u, 20000u);
    /* Apply full SM8750 MMNOC camera static QoS (verified against Xiaomi 15 qnoc-sun.ko & qnoc-qos.ko)
     * BEFORE opening CPAS RT/NRT Q-channels:
     *   0x29008, 0x2A008: qnm_camnoc_hf_qos[0..1]     (prio=0, urg_fwd=1, prio_fwd_dis=0 -> 0x00000008)
     *   0x2B008:          qnm_camnoc_nrt_icp_sf_qos   (prio=4, urg_fwd=1, prio_fwd_dis=1 -> 0x01000048)
     *   0x2C008, 0x2D008: qnm_camnoc_sf_qos[0..1]     (prio=0, urg_fwd=1, prio_fwd_dis=0 -> 0x00000008, OFE & IPE0!)
     *   0x37008:          qnm_camnoc_rt_cdm_sf_qos    (prio=2, urg_fwd=1, prio_fwd_dis=1 -> 0x01000028) */
    {
        static const ULONG kIcpMnocQosRegs[6] = {
            0x29008u, 0x2A008u, 0x2B008u, 0x2C008u, 0x2D008u, 0x37008u,
        };
        static const ULONG kIcpMnocQosVals[6] = {
            0x00000008u, 0x00000008u, 0x01000048u, 0x00000008u, 0x00000008u, 0x01000028u,
        };
        PLATFORM_LOCK_GUARD mnoc_guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&mnoc_guard, FALSE))) {
            for (ULONG i = 0; i < RTL_NUMBER_OF(kIcpMnocQosRegs); i++) {
                ULONG off = kIcpMnocQosRegs[i];
                ULONG orig = Rd32(gIcpBus.Mnoc, off);
                ULONG reqv = (orig & ~CAM_MNOC_QOS_MASK) | kIcpMnocQosVals[i];
                if (orig != reqv) {
                    TopSaveWr32(gIcpBus.MnocSaves, &gIcpBus.MnocSaveCount, RTL_NUMBER_OF(gIcpBus.MnocSaves),
                                gIcpBus.Mnoc, off, reqv);
                }
            }
            (VOID)PlatformLockRelease(&mnoc_guard);
        }
    }
    SleepUs(10u);
    Wr32(cpas, 0xECu, 1u);
    Wr32(cpas, 0xF4u, 1u);
    st = PollReg(cpas, 0xF0u, 1u, 1u, 20000u);
    if (NT_SUCCESS(st)) st = PollReg(cpas, 0xF8u, 1u, 1u, 20000u);
    if (!NT_SUCCESS(st)) goto fail;

    /* cam_cpastop_poweron uses regbase 7 (cam_cpas_secure) for its
     * 0x1C write. Dada has no such resource. Do not alias it to CPAS_TOP. */

    /* 5b. TZ secure QoS static init (qcom_scm_camera_update_camnoc_qos(0, 0, 0)) */
    gIcpBus.QosStatus = STATUS_UNSUCCESSFUL;
    gIcpBus.QosMode1Status = STATUS_UNSUCCESSFUL;
    if ((Rd32(cpas, 0xF0u) & 1u) && (Rd32(cpas, 0xF8u) & 1u)) {
        NTSTATUS qos_st = ScmCall(QCOM_SCM_FN_CAM_UPDATE_QOS, 0x83ULL, 0ULL, 0ULL, 0ULL, NULL);
        if (!NT_SUCCESS(qos_st)) {
            qos_st = ScmCall(QCOM_SCM_FN_CAM_UPDATE_QOS, 0x03ULL, 0ULL, 0ULL, 0ULL, NULL);
        }
        gIcpBus.QosStatus = qos_st;
        if (!NT_SUCCESS(qos_st)) {
            DbgPrint("dada_isp: pre-GDSC CAM_UPDATE_QOS failed 0x%08x\n", (ULONG)qos_st);
        }
    }

    /* 6. Enable IPE0 (ICP0 engine) & OFE (ICP1 engine) PLL1/PLL2 -> RCGs -> pre-GDSC BCR -> GDSCs -> CPAS clamps -> branches.
     *    BCR MUST be pulsed BEFORE enabling IPE0/OFE GDSCs and clearing CPAS 0x40/0x100 clamps (matches 1f63d49
     *    non-resetting baseline; pulsing BCR while GDSCs & CPAS Q-channel are live wedges AXI/NIU state).
     *    With mmcx.lvl voted to TURBO (384), lock PLL1/PLL2 at 1497.6 MHz VCO (L=0x4E) -> 748.8 MHz out_even
     *    for >2.2x higher OFE + IPE0 4K60 throughput over the 332.5/338.8 MHz LOW_SVS boot clocks. */
    st = EnablePll(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                   gTopPower.Camcc, 0x1000u, 0x4Eu, 0x0000u, 0x0400u); /* PLL1: 748.8 MHz out_even */
    if (NT_SUCCESS(st)) {
        st = EnablePll(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x2000u, 0x4Eu, 0x0000u, 0x0400u); /* PLL2: 748.8 MHz out_even */
    }
    if (NT_SUCCESS(st)) {
        /* cam_cc_ipe_nps_clk_src (0x10190) -> src 4 (PLL1_OUT_EVEN), div 1 (shared by ipe_nps_clk & ipe_pps_clk) */
        st = EnableRcg(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x10190u, 0x100401u, TRUE);
    }
    if (NT_SUCCESS(st)) {
        /* cam_cc_ofe_clk_src (0x1011C) -> src 5 (PLL2_OUT_EVEN), div 1 */
        st = EnableRcg(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x1011Cu, 0x100501u, TRUE);
    }
    if (NT_SUCCESS(st)) {
        ULONG ipe_bcr = Rd32(gTopPower.Camcc, 0x10178u);
        Wr32(gTopPower.Camcc, 0x10178u, ipe_bcr | 1u);
        SleepUs(10u);
        Wr32(gTopPower.Camcc, 0x10178u, ipe_bcr & ~1u);
        SleepUs(10u);
        ULONG ofe_bcr = Rd32(gTopPower.Camcc, 0x100C4u);
        Wr32(gTopPower.Camcc, 0x100C4u, ofe_bcr | 1u);
        SleepUs(10u);
        Wr32(gTopPower.Camcc, 0x100C4u, ofe_bcr & ~1u);
        SleepUs(10u);
    }
    if (NT_SUCCESS(st)) {
        st = EnableGdsc(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                        gTopPower.Camcc, DADA_CAMCC_IPE0_GDSC);
    }
    if (NT_SUCCESS(st)) {
        st = EnableGdsc(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                        gTopPower.Camcc, DADA_CAMCC_OFE_GDSC);
    }
    if (NT_SUCCESS(st)) {
        /* Deassert IPE0 (0x040) & OFE (0x100) CPAS power-collapse clamps BEFORE ungating clocks
         * (verified against SM8750 camera.ko cam_ipe_process_cmd & cam_ofe_handle_resume) */
        TopSaveWr32(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                    cpas, 0x040u, 0u);
        TopSaveWr32(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                    cpas, 0x100u, 0u);
    }
    static const ULONG kIpeOfeBranches[] = {
        /* IPE0 (6 branches from qcom,ipe0@ac42000) */
        0x101D4u, /* cam_cc_ipe_nps_ahb_clk */
        0x101D8u, /* cam_cc_ipe_nps_fast_ahb_clk */
        0x101DCu, /* cam_cc_ipe_pps_fast_ahb_clk */
        0x101A8u, /* cam_cc_ipe_nps_clk */
        0x101BCu, /* cam_cc_ipe_pps_clk */
        0x101B8u, /* cam_cc_camnoc_nrt_ipe_nps_clk */
        /* OFE (10 branches from qcom,ofe@ac2a000) */
        0x10118u, /* cam_cc_ofe_ahb_clk */
        0x100F4u, /* cam_cc_ofe_main_fast_ahb_clk */
        0x100F8u, /* cam_cc_ofe_anchor_fast_ahb_clk */
        0x100FCu, /* cam_cc_ofe_hdr_fast_ahb_clk */
        0x10134u, /* cam_cc_ofe_main_clk */
        0x10148u, /* cam_cc_ofe_anchor_clk */
        0x1015Cu, /* cam_cc_ofe_hdr_clk */
        0x10144u, /* cam_cc_camnoc_nrt_ofe_main_clk */
        0x10158u, /* cam_cc_camnoc_nrt_ofe_anchor_clk */
        0x1016Cu, /* cam_cc_camnoc_nrt_ofe_hdr_clk */
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kIpeOfeBranches) && NT_SUCCESS(st); i++) {
        st = EnableBranch(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                          gTopPower.Camcc, kIpeOfeBranches[i], TRUE);
        if (!NT_SUCCESS(st)) {
            DbgPrint("dada_isp: EnableBranch(0x%05x, forced=1) failed 0x%08x (reg=0x%08x)\n",
                     kIpeOfeBranches[i], (ULONG)st, Rd32(gTopPower.Camcc, kIpeOfeBranches[i]));
        }
    }
    if (!NT_SUCCESS(st)) goto fail;

    /* 6b. Run TZ secure CAMNOC QoS update (Mode 0 static only, matching SM8750 camera.ko cam_cpastop_poweron;
     *     skip Mode 1 override and TBU ATOS writes during bring-up). */
    if ((Rd32(cpas, 0xF0u) & 1u) && (Rd32(cpas, 0xF8u) & 1u)) {
        NTSTATUS qos_st = ScmCall(QCOM_SCM_FN_CAM_UPDATE_QOS, 0x83ULL, 0ULL, 0ULL, 0ULL, NULL);
        if (!NT_SUCCESS(qos_st)) {
            qos_st = ScmCall(QCOM_SCM_FN_CAM_UPDATE_QOS, 0x03ULL, 0ULL, 0ULL, 0ULL, NULL);
        }
        gIcpBus.QosStatus = qos_st;
        gIcpBus.QosMode1Status = STATUS_NOT_SUPPORTED;
        if (!NT_SUCCESS(qos_st)) {
            DbgPrint("dada_isp: post-GDSC CAM_UPDATE_QOS(mode=0) failed 0x%08x\n", (ULONG)qos_st);
        }
    }

    gIcpBus.RefCount = 1u;
    return STATUS_SUCCESS;

fail:
    gIcpBus.RefCount = 1u;
    IcpBusReleaseLocked();
    return st;
}

static VOID IcpBusReleaseLocked(VOID) {
    if (gIcpBus.RefCount == 0u) return;
    if (gIcpBus.RefCount > 1u) {
        gIcpBus.RefCount--;
        return;
    }
    /* Never gate off CAMCC/GDSCs/CPAS/CAMNOC_NRT while any ICP core is still wedged or had a HW timeout (would deadlock AXI -> SoC WDT reset) */
    if (gCores[0].HwWedged || gCores[1].HwWedged || gCores[0].UnsafeToTeardown || gCores[1].UnsafeToTeardown) return;
    gIcpBus.RefCount = 0u;

    /* Gate off kIpeOfeBranches, IPE0/OFE GDSCs, RCGs, and PLLs BEFORE closing CPAS Q-channels / CAMNOC AXI branches */
    TopRestoreAllRegs(gIcpBus.BusSaves, gIcpBus.BusSaveCount);
    gIcpBus.BusSaveCount = 0u;
    if (gIcpBus.CpasBusOn && gIcpBus.Cpas) {
        Wr32(gIcpBus.Cpas, 0xECu, 0u);
        Wr32(gIcpBus.Cpas, 0xF4u, 0u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 0u, 50000u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 0u, 50000u);
        gIcpBus.CpasBusOn = FALSE;
    }
    /* Restore MNOC QoS under shared platform lock AFTER CPAS Q-channels are closed (mirroring acquire order) */
    if (gIcpBus.MnocSaveCount > 0u && gIcpBus.Mnoc) {
        PLATFORM_LOCK_GUARD mnoc_guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&mnoc_guard, FALSE))) {
            while (gIcpBus.MnocSaveCount > 0u) {
                gIcpBus.MnocSaveCount--;
                ISP_REG_SAVE *s = &gIcpBus.MnocSaves[gIcpBus.MnocSaveCount];
                ULONG cur = Rd32(s->Base, s->Offset);
                Wr32(s->Base, s->Offset, CamMnocQosRestore(cur, s->Original));
            }
            (VOID)PlatformLockRelease(&mnoc_guard);
        }
        gIcpBus.MnocSaveCount = 0u;
    }
    TopRestoreAllRegs(gIcpBus.CamnocSaves, gIcpBus.CamnocSaveCount);
    gIcpBus.CamnocSaveCount = 0u;
    if (gIcpBus.CrmOwned && gIcpBus.Crm) {
        for (ULONG i = RTL_NUMBER_OF(kPerfDomains); i > 0u; i--) {
            ULONG slot = i - 1u;
            if (!(gIcpBus.CrmPerfMask & (1u << slot))) continue;
            ULONG off = 0x11Cu + kPerfDomains[slot] * 0x20u;
            (VOID)CrmWriteStates(gIcpBus.Crm, off, gIcpBus.CrmPerfStates[slot]);
            (VOID)CrmTransfer(gIcpBus.Crm, off, gIcpBus.CrmPerfOriginal[slot]);
            gIcpBus.CrmPerfMask &= ~(1u << slot);
        }
        ULONG bw_orig[2] = { gIcpBus.CrmBwStates[0] | 0xE0000000u, gIcpBus.CrmBwStates[1] | 0xE0000000u };
        (VOID)CrmWriteStates(gIcpBus.Crm, 0x21Cu, bw_orig);
        (VOID)CrmTransfer(gIcpBus.Crm, 0x21Cu, (gIcpBus.CrmOriginal & 0x1FFFFFFFu) | 0xE0000000u);
        gIcpBus.CrmOwned = FALSE;
    }
    /* Restore CRM_DRV_CFG ONLY AFTER CrmWriteStates/CrmTransfer complete so CRM DRV remains enabled during teardown */
    if (gIcpBus.CrmCfgSaveCount > 0u) {
        TopRestoreAllRegs(gIcpBus.CrmCfgSaves, gIcpBus.CrmCfgSaveCount);
        gIcpBus.CrmCfgSaveCount = 0u;
    }
    if (gIcpBus.CamnocNrt) { MmUnmapIoSpace(gIcpBus.CamnocNrt, DADA_CAMNOC_NRT_SIZE); gIcpBus.CamnocNrt = NULL; }
    if (gIcpBus.Mnoc)      { MmUnmapIoSpace(gIcpBus.Mnoc, DADA_MNOC_SIZE); gIcpBus.Mnoc = NULL; }
    if (gIcpBus.Cpas) { MmUnmapIoSpace(gIcpBus.Cpas, DADA_CPAS_SIZE); gIcpBus.Cpas = NULL; }
    if (gIcpBus.Crm)  { MmUnmapIoSpace(gIcpBus.Crm, DADA_CAM_CRM_SIZE); gIcpBus.Crm = NULL; }
    if (gTopPower.Rsc && gIcpBus.BcmVoteCount > 0u) {
        RpmhRestoreAll(gTopPower.Rsc, gIcpBus.BcmVotes, gIcpBus.BcmVoteCount);
        gIcpBus.BcmVoteCount = 0u;
    }
    if (gIcpBus.TopAcquired) {
        TopPowerReleaseLocked();
        gIcpBus.TopAcquired = FALSE;
    }
}

NTSTATUS DadaIspTopPowerAcquire(VOID) {
    (VOID)EnsureWaitLockLocal(&gPowerLock);
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    NTSTATUS st = TopPowerAcquireLocked();
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
    return st;
}

VOID DadaIspTopPowerRelease(VOID) {
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    TopPowerReleaseLocked();
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
}

NTSTATUS DadaIspIcpBusAcquire(VOID) {
    (VOID)EnsureWaitLockLocal(&gPowerLock);
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    NTSTATUS st = IcpBusAcquireLocked();
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
    return st;
}

VOID DadaIspIcpBusRelease(VOID) {
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    IcpBusReleaseLocked();
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
}

/* ---- File read helper (Windows kernel PASSIVE_LEVEL) ---- */
static NTSTATUS ReadKernelFile(const WCHAR *nt_path, PUCHAR *out_buf, ULONG *out_size, ULONG max_bytes) {
    *out_buf = NULL;
    *out_size = 0;
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, nt_path);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb = {0};
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi = {0};
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 || (ULONGLONG)fsi.EndOfFile.QuadPart > max_bytes) {
        ZwClose(h);
        return NT_SUCCESS(st) ? STATUS_FILE_TOO_LARGE : st;
    }

    ULONG sz = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, 'fIsD');
    if (!buf) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER off = {0};
    st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, sz, &off, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st) || iosb.Information != sz) {
        ExFreePoolWithTag(buf, 'fIsD');
        return NT_SUCCESS(st) ? STATUS_END_OF_FILE : st;
    }
    *out_buf = buf;
    *out_size = sz;
    return STATUS_SUCCESS;
}

static VOID FormatSegPath(WCHAR *dst, ULONG cap_chars, const WCHAR *prefix, ULONG seg_idx, BOOLEAN is_mdt) {
    ULONG pos = 0;
    while (prefix[pos] && pos + 8u < cap_chars) {
        dst[pos] = prefix[pos];
        pos++;
    }
    dst[pos++] = L'.';
    if (is_mdt) {
        dst[pos++] = L'm';
        dst[pos++] = L'd';
        dst[pos++] = L't';
    } else {
        dst[pos++] = L'b';
        dst[pos++] = (WCHAR)(L'0' + ((seg_idx / 10u) % 10u));
        dst[pos++] = (WCHAR)(L'0' + (seg_idx % 10u));
    }
    dst[pos] = L'\0';
}

static NTSTATUS WriteKernelFile(const WCHAR *nt_path, const UCHAR *buf, ULONG size);
static VOID TraceAppendStr(CHAR *buf, ULONG cap, ULONG *pos, const CHAR *s);
static VOID TraceAppendHex32(CHAR *buf, ULONG cap, ULONG *pos, ULONG v);
static VOID PersistNrtDiagTrace(const CHAR *tag, ULONG extra0, ULONG extra1);

static VOID CaptureCoreDebugLog(ISP_CORE_RUNTIME *core) {
    if (!core || !core->SharedVa) return;
    DADA_ISP_CORE_STATE *st = &core->State;
    ULONG out_pos = 0u;
    DADA_HFI_Q_HDR *dbg_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_DBG_INDEX);
    if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
        ULONG dbg_bytes = dbg_q->qhdr_write_idx * 4u;
        if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
        const UCHAR *dbg_ring = core->SharedVa + DADA_HFI_DBG_RING_OFFSET;
        /* Collect the newest HFI_MSG_SYS_DEBUG packets that fit in SfrMessage[512] */
        ULONG pkt_offs[64];
        ULONG pkt_cnt = 0u;
        ULONG off = 0u;
        while (off + 8u <= dbg_bytes && pkt_cnt < RTL_NUMBER_OF(pkt_offs)) {
            ULONG pkt_sz = *(const ULONG *)(dbg_ring + off);
            if (pkt_sz < 8u || (pkt_sz & 3u) != 0u || off + pkt_sz > dbg_bytes) break;
            pkt_offs[pkt_cnt++] = off;
            off += pkt_sz;
        }
        /* Start from the last 4 packets so we always see the newest firmware log lines */
        ULONG first = (pkt_cnt > 4u) ? (pkt_cnt - 4u) : 0u;
        for (ULONG p = first; p < pkt_cnt && out_pos + 2u < sizeof(st->SfrMessage); p++) {
            ULONG poff = pkt_offs[p];
            ULONG pkt_sz = *(const ULONG *)(dbg_ring + poff);
            ULONG start = (pkt_sz > 24u) ? (poff + 24u) : (poff + 8u);
            if (out_pos > 0u && out_pos + 3u < sizeof(st->SfrMessage)) {
                st->SfrMessage[out_pos++] = (UCHAR)' ';
                st->SfrMessage[out_pos++] = (UCHAR)'|';
                st->SfrMessage[out_pos++] = (UCHAR)' ';
            }
            for (ULONG i = start; i < poff + pkt_sz && out_pos + 1u < sizeof(st->SfrMessage); i++) {
                UCHAR ch = dbg_ring[i];
                if (ch == 0u) break;
                if (ch >= 0x20u && ch <= 0x7Eu) st->SfrMessage[out_pos++] = ch;
            }
        }
    }
    if (out_pos == 0u) {
        const UCHAR *sfr_msg = core->SharedVa + DADA_HFI_SFR_OFFSET + 4u;
        for (ULONG i = 0u; i + 1u < sizeof(st->SfrMessage); i++) {
            UCHAR ch = sfr_msg[i];
            if (ch == 0u) break;
            st->SfrMessage[out_pos++] = (ch >= 0x20u && ch <= 0x7Eu) ? ch : (UCHAR)' ';
        }
    }
    st->SfrMessage[out_pos] = 0u;
}

static VOID AppendAsciiStr(UCHAR *dst, ULONG cap, ULONG *pos, const CHAR *s) {
    while (*s && *pos + 1u < cap) {
        dst[(*pos)++] = (UCHAR)(*s++);
    }
    if (*pos < cap) dst[*pos] = 0u;
}

static VOID AppendHex32(UCHAR *dst, ULONG cap, ULONG *pos, ULONG val) {
    static const CHAR kHex[] = "0123456789abcdef";
    for (int shift = 28; shift >= 0 && *pos + 1u < cap; shift -= 4) {
        dst[(*pos)++] = (UCHAR)kHex[(val >> shift) & 0xFu];
    }
    if (*pos < cap) dst[*pos] = 0u;
}

static VOID AppendHex8(UCHAR *dst, ULONG cap, ULONG *pos, ULONG val) {
    static const CHAR kHex[] = "0123456789abcdef";
    for (int shift = 4; shift >= 0 && *pos + 1u < cap; shift -= 4) {
        dst[(*pos)++] = (UCHAR)kHex[(val >> shift) & 0xFu];
    }
    if (*pos < cap) dst[*pos] = 0u;
}

static VOID AppendHex64(UCHAR *dst, ULONG cap, ULONG *pos, ULONGLONG val) {
    AppendHex32(dst, cap, pos, (ULONG)(val >> 32));
    AppendHex32(dst, cap, pos, (ULONG)(val & 0xFFFFFFFFULL));
}

static VOID AppendDec32(UCHAR *dst, ULONG cap, ULONG *pos, ULONG val) {
    CHAR tmp[12];
    ULONG n = 0u;
    if (val == 0u) {
        tmp[n++] = '0';
    } else {
        while (val > 0u && n < sizeof(tmp)) {
            tmp[n++] = (CHAR)('0' + (val % 10u));
            val /= 10u;
        }
    }
    while (n > 0u && *pos + 1u < cap) {
        dst[(*pos)++] = (UCHAR)tmp[--n];
    }
    if (*pos < cap) dst[*pos] = 0u;
}

static VOID PrependTagBuf(UCHAR dst[512], const UCHAR *tag, ULONG tpos) {
    UCHAR old[512];
    RtlCopyMemory(old, dst, sizeof(old));
    old[sizeof(old) - 1u] = 0u;
    ULONG out = 0u;
    for (ULONG i = 0u; i < tpos && out + 1u < 512u; i++) {
        dst[out++] = tag[i];
    }
    for (ULONG i = 0u; old[i] != 0u && out + 1u < 512u; i++) {
        dst[out++] = old[i];
    }
    dst[out] = 0u;
}

static VOID PrependSentinelTag(UCHAR dst[512], ULONG y_chg, ULONG uv_chg, UCHAR b0, UCHAR b1) {
    UCHAR tag[96];
    ULONG tpos = 0u;
    tag[0] = 0u;
    AppendAsciiStr(tag, sizeof(tag), &tpos, "SENTINEL[yChg=");
    AppendHex32(tag, sizeof(tag), &tpos, y_chg);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",uvChg=");
    AppendHex32(tag, sizeof(tag), &tpos, uv_chg);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",b0=");
    AppendHex8(tag, sizeof(tag), &tpos, (ULONG)b0);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",b1=");
    AppendHex8(tag, sizeof(tag), &tpos, (ULONG)b1);
    AppendAsciiStr(tag, sizeof(tag), &tpos, "] ");
    PrependTagBuf(dst, tag, tpos);
}

typedef struct _ISP_CAMNOC_NRT_DIAG {
    BOOLEAN Valid;
    ULONG MainCtl;   /* +0x08 */
    ULONG ErrVld;    /* +0x10 */
    ULONG ErrLog[6]; /* +0x20..+0x34 */
} ISP_CAMNOC_NRT_DIAG;

static VOID CamnocNrtClearStaleErrLocked(VOID) {
    if (!gIcpBus.CamnocNrt || !gIcpBus.Cpas || !gIcpBus.CpasBusOn) return;
    if (!(Rd32(gIcpBus.Cpas, 0xF8u) & 1u)) return; /* NRT Q-channel must be open */
    /* Read-only diagnostic check ONLY: 0x0AC62014 (ERR_CLR) is TZ XPU-protected, never write from HLOS. */
    ULONG vld = Rd32(gIcpBus.CamnocNrt, 0x10u);
    if (vld & 1u) {
        DbgPrint("dada_isp: CAMNOC_NRT pre-submit stale err vld=0x%08x e0=0x%08x e1=0x%08x\n",
                 vld, Rd32(gIcpBus.CamnocNrt, 0x20u), Rd32(gIcpBus.CamnocNrt, 0x24u));
    }
}

static VOID CamnocNrtReadDiagLocked(_Out_ ISP_CAMNOC_NRT_DIAG *out) {
    RtlZeroMemory(out, sizeof(*out));
    if (!gIcpBus.CamnocNrt || !gIcpBus.Cpas || !gIcpBus.CpasBusOn) return;
    if (!(Rd32(gIcpBus.Cpas, 0xF8u) & 1u)) return; /* NRT Q-channel must be open */
    out->MainCtl = Rd32(gIcpBus.CamnocNrt, 0x08u);
    out->ErrVld  = Rd32(gIcpBus.CamnocNrt, 0x10u);
    for (ULONG i = 0u; i < 6u; i++) {
        out->ErrLog[i] = Rd32(gIcpBus.CamnocNrt, 0x20u + i * 4u);
    }
    out->Valid = TRUE;
}

static VOID CamnocNrtClearStaleErr(VOID) {
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    CamnocNrtClearStaleErrLocked();
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
}

static VOID CamnocNrtReadDiag(_Out_ ISP_CAMNOC_NRT_DIAG *out) {
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    CamnocNrtReadDiagLocked(out);
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);
}

static VOID PrependNrtTag(UCHAR dst[512], const ISP_CAMNOC_NRT_DIAG *n) {
    if (!n || !n->Valid) return;
    UCHAR tag[160];
    ULONG tpos = 0u;
    tag[0] = 0u;
    AppendAsciiStr(tag, sizeof(tag), &tpos, "NRT[ctl=");
    AppendHex32(tag, sizeof(tag), &tpos, n->MainCtl);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",vld=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrVld);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e0=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[0]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e1=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[1]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e2=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[2]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e3=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[3]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e4=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[4]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",e5=");
    AppendHex32(tag, sizeof(tag), &tpos, n->ErrLog[5]);
    AppendAsciiStr(tag, sizeof(tag), &tpos, "] ");
    PrependTagBuf(dst, tag, tpos);
}

static VOID PrependSmmuFaultTag(UCHAR dst[512],
                                const ISP_SMMU_CB_FAULT_REPLY *f63,
                                const ISP_SMMU_CB_FAULT_REPLY *f62,
                                ULONG mapped_blocks) {
    UCHAR tag[256];
    ULONG tpos = 0u;
    tag[0] = 0u;
    AppendAsciiStr(tag, sizeof(tag), &tpos, "SMMU[cb63:sc=");
    AppendHex32(tag, sizeof(tag), &tpos, f63->Sctlr);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",fsr=");
    AppendHex32(tag, sizeof(tag), &tpos, f63->Fsr);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",far=");
    AppendHex64(tag, sizeof(tag), &tpos, f63->Far);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",syn=");
    AppendHex32(tag, sizeof(tag), &tpos, f63->Fsynr0);
    AppendAsciiStr(tag, sizeof(tag), &tpos, " cb62:sc=");
    AppendHex32(tag, sizeof(tag), &tpos, f62->Sctlr);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",fsr=");
    AppendHex32(tag, sizeof(tag), &tpos, f62->Fsr);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",far=");
    AppendHex64(tag, sizeof(tag), &tpos, f62->Far);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",syn=");
    AppendHex32(tag, sizeof(tag), &tpos, f62->Fsynr0);
    AppendAsciiStr(tag, sizeof(tag), &tpos, " gf=");
    AppendHex32(tag, sizeof(tag), &tpos, f63->Gfsr);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",gfar=");
    AppendHex64(tag, sizeof(tag), &tpos, f63->Gfar);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",ovl=");
    AppendDec32(tag, sizeof(tag), &tpos, f63->OverlappingSmrCount);
    AppendAsciiStr(tag, sizeof(tag), &tpos, ",blk=");
    AppendDec32(tag, sizeof(tag), &tpos, mapped_blocks);
    AppendAsciiStr(tag, sizeof(tag), &tpos, "] ");
    PrependTagBuf(dst, tag, tpos);
}

static VOID StreamCacheCleanInvalidate(_In_opt_ PVOID va, _In_ ULONG bytes);

/* ---- Snapshot (pure read-only, clock-gated safe) ---- */
VOID DadaIspFillSnapshot(_Out_ DADA_ISP_SNAPSHOT *out) {
    RtlZeroMemory(out, sizeof(*out));
    out->Size = sizeof(*out);
    out->Abi = DADA_ISP_ABI_VERSION;

    /* Never touch CAMCC (0x0ADE0000) unless GCC_CAMERA_AHB_CBCR (0x00126004) CLK_OFF (bit 31) is clear.
     * Reading unclocked CAMCC on SM8750 stalls the AHB/NOC bus and hangs the SoC. */
    BOOLEAN camcc_clocked = FALSE;
    ULONG qtb_sf_clk = 0u, qtb_sf_gds = 0u, gcc_sf_axi = 0u, qtb_hf_clk = 0u;
    ULONG vclk_smmu = 0u, vclk_tcu = 0u, vgds_smmu = 0u, vgds_tcu = 0u, vgds_hf = 0u;
    PUCHAR gcc = MapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, TRUE);
    if (gcc) {
        ULONG gcc_cam_ahb = Rd32(gcc, 0x26004u);
        camcc_clocked = ((gcc_cam_ahb & 0x80000000u) == 0u);
        gcc_sf_axi = Rd32(gcc, 0x26024u);
        qtb_sf_clk = Rd32(gcc, 0x7D014u);
        qtb_hf_clk = Rd32(gcc, 0x7D018u);
        qtb_sf_gds = Rd32(gcc, 0x7D054u);
        vclk_smmu  = Rd32(gcc, 0x7D028u);
        vclk_tcu   = Rd32(gcc, 0x7D02Cu);
        vgds_hf    = Rd32(gcc, 0x7D050u);
        vgds_smmu  = Rd32(gcc, 0x7D064u);
        vgds_tcu   = Rd32(gcc, 0x7D068u);
        MmUnmapIoSpace(gcc, DADA_GCC_SIZE);
    }

    ULONG nrt_axi = 0u, rt_axi = 0u, pll1_mode = 0u, pll2_mode = 0u;
    ULONG camnoc_rcg_cmd = 0u, camnoc_rcg_cfg = 0u;
    ULONG mnoc_2b008 = 0u, mnoc_2c008 = 0u, mnoc_2d008 = 0u;
    ULONG ipe_nps_cbcr = 0u, ipe_pps_cbcr = 0u, ipe_nrt_cbcr = 0u;
    ULONG ofe_main_cbcr = 0u, ofe_nrt_cbcr = 0u;
    ULONG ipe_rcg_cfg = 0u, ofe_rcg_cfg = 0u;
    ULONG ipe_gdscr = 0u, ofe_gdscr = 0u;
    if (camcc_clocked) {
        PUCHAR camcc = MapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, TRUE);
        if (camcc) {
            out->TitanTopGdsc = Rd32(camcc, DADA_CAMCC_TITAN_TOP_GDSC + 4u);
            out->Ipe0Gdsc     = Rd32(camcc, DADA_CAMCC_IPE0_GDSC + 4u);
            out->OfeGdsc      = Rd32(camcc, DADA_CAMCC_OFE_GDSC + 4u);
            ipe_gdscr         = Rd32(camcc, DADA_CAMCC_IPE0_GDSC);
            ofe_gdscr         = Rd32(camcc, DADA_CAMCC_OFE_GDSC);
            camnoc_rcg_cmd    = Rd32(camcc, 0x112E8u);
            camnoc_rcg_cfg    = Rd32(camcc, 0x112ECu);
            rt_axi            = Rd32(camcc, 0x11300u);
            nrt_axi           = Rd32(camcc, 0x11310u);
            pll1_mode         = Rd32(camcc, 0x1000u);
            pll2_mode         = Rd32(camcc, 0x2000u);
            ipe_rcg_cfg       = Rd32(camcc, 0x10194u);
            ofe_rcg_cfg       = Rd32(camcc, 0x10120u);
            ipe_nps_cbcr      = Rd32(camcc, 0x101A8u);
            ipe_pps_cbcr      = Rd32(camcc, 0x101BCu);
            ipe_nrt_cbcr      = Rd32(camcc, 0x101B8u);
            ofe_main_cbcr     = Rd32(camcc, 0x10134u);
            ofe_nrt_cbcr      = Rd32(camcc, 0x10144u);
            MmUnmapIoSpace(camcc, DADA_CAMCC_SIZE);
        }
    }

    ULONG crm_dom_cfg[8] = {0};
    ULONG vcd[RTL_NUMBER_OF(kPerfDomains) + 1u] = {0};
    ULONG qos_diff = MAXULONG;
    ULONG crm_perf_packed = 0u;
    BOOLEAN have_bus_diag = FALSE;
    NTSTATUS qos0_st = STATUS_UNSUCCESSFUL, qos1_st = STATUS_UNSUCCESSFUL;
    NTSTATUS sf_tbu_st = STATUS_NOT_SUPPORTED, ofe_tbu_st = STATUS_NOT_SUPPORTED;
    NTSTATUS ipe_tbu_st = STATUS_NOT_SUPPORTED, hf_tbu_st = STATUS_NOT_SUPPORTED;
    ULONGLONG sf_tbu_s[8] = {0}, hf_tbu_s[8] = {0};
    ULONG bcm_after[4] = {0};
    ULONG nrt_niu_5638 = 0u, nrt_niu_4a88 = 0u, nrt_niu_6838 = 0u;
    ULONG nrt_niu_6438 = 0u, nrt_niu_6448 = 0u, nrt_niu_6508 = 0u, nrt_niu_6e38 = 0u, nrt_niu_6e48 = 0u;
    ULONG ipe_pwr_st = 0u, ipe_pwr_ctrl = 0u;
    ULONG ofe_pwr_st = 0u, ofe_pwr_ctrl = 0u;
    ISP_CAMNOC_NRT_DIAG snap_nrt;
    RtlZeroMemory(&snap_nrt, sizeof(snap_nrt));
    if (gPowerLock != NULL) WdfWaitLockAcquire(gPowerLock, NULL);
    /* Only read camera core registers when our driver actively holds TopPower & AHB branch clocks */
    if (camcc_clocked && gTopPower.RefCount > 0u && (out->TitanTopGdsc & 0x10000u)) {
        have_bus_diag = (gIcpBus.RefCount > 0u);
        qos0_st = gIcpBus.QosStatus;
        qos1_st = gIcpBus.QosMode1Status;
        sf_tbu_st = gIcpBus.SfTbuStatus;
        ofe_tbu_st = gIcpBus.OfeTbuStatus;
        ipe_tbu_st = gIcpBus.IpeTbuStatus;
        hf_tbu_st = gIcpBus.HfTbuStatus;
        RtlCopyMemory(sf_tbu_s, gIcpBus.SfTbuSample, sizeof(sf_tbu_s));
        RtlCopyMemory(hf_tbu_s, gIcpBus.HfTbuSample, sizeof(hf_tbu_s));
        for (ULONG i = 0; i < 4u; i++) bcm_after[i] = gTopPower.BcmAfter[i];
        if (have_bus_diag) {
            CamnocNrtReadDiagLocked(&snap_nrt);
            if (gIcpBus.Mnoc) {
                mnoc_2b008 = Rd32(gIcpBus.Mnoc, 0x2B008u);
                mnoc_2c008 = Rd32(gIcpBus.Mnoc, 0x2C008u);
                mnoc_2d008 = Rd32(gIcpBus.Mnoc, 0x2D008u);
            }
            if (NrtOpenLocked()) {
                qos_diff = NrtMismatchLocked(kNrtQosReference, RTL_NUMBER_OF(kNrtQosReference));
                nrt_niu_5638 = Rd32(gIcpBus.CamnocNrt, 0x5638u);
                nrt_niu_4a88 = Rd32(gIcpBus.CamnocNrt, 0x4A88u);
                nrt_niu_6838 = Rd32(gIcpBus.CamnocNrt, 0x6838u);
                nrt_niu_6438 = Rd32(gIcpBus.CamnocNrt, 0x6438u);
                nrt_niu_6448 = Rd32(gIcpBus.CamnocNrt, 0x6448u);
                nrt_niu_6508 = Rd32(gIcpBus.CamnocNrt, 0x6508u);
                nrt_niu_6e38 = Rd32(gIcpBus.CamnocNrt, 0x6E38u);
                nrt_niu_6e48 = Rd32(gIcpBus.CamnocNrt, 0x6E48u);
            }
        }
        PUCHAR cpas = MapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, TRUE);
        if (cpas) {
            out->CpasHwVersion   = Rd32(cpas, 0u);
            out->CpasFeatureInfo = Rd32(cpas, 4u);
            ipe_pwr_st           = Rd32(cpas, 0x3Cu); /* IPE0_PWR_STATUS */
            ipe_pwr_ctrl         = Rd32(cpas, 0x40u); /* IPE0_PWR_CTRL */
            ofe_pwr_st           = Rd32(cpas, 0xFCu); /* OFE_PWR_STATUS */
            ofe_pwr_ctrl         = Rd32(cpas, 0x100u); /* OFE_PWR_CTRL */
            MmUnmapIoSpace(cpas, DADA_CPAS_SIZE);
        }
        PUCHAR crm = MapMmio(DADA_CAM_CRM_PHYS, DADA_CAM_CRM_SIZE, TRUE);
        if (crm) {
            out->CrmVersion = Rd32(crm, 0x4D00u);
            if (have_bus_diag) {
                for (ULONG i = 0; i < RTL_NUMBER_OF(kPerfDomains); i++)
                    vcd[i] = Rd32(crm, DADA_CESTA_VCD_STATUS(kPerfDomains[i]));
                vcd[RTL_NUMBER_OF(kPerfDomains)] = Rd32(crm, DADA_CESTA_VCD_STATUS(DADA_CESTA_BW_DOMAIN));
            }
            for (ULONG d = 0; d < 8u; d++) {
                ULONG perf = Rd32(crm, 0x11Cu + d * 0x20u) & 7u;
                crm_perf_packed |= (perf << ((7u - d) * 4u));
                crm_dom_cfg[d] = Rd32(crm, 0x2768u + d * 0x210u);
            }
            MmUnmapIoSpace(crm, DADA_CAM_CRM_SIZE);
        }
        PUCHAR cci0 = MapMmio(DADA_CCI0_PHYS, DADA_CCI0_SIZE, TRUE);
        if (cci0) { out->Cci0Version = Rd32(cci0, 0u); MmUnmapIoSpace(cci0, DADA_CCI0_SIZE); }
        PUCHAR cci1 = MapMmio(DADA_CCI1_PHYS, DADA_CCI1_SIZE, TRUE);
        if (cci1) { out->Cci1Version = Rd32(cci1, 0u); MmUnmapIoSpace(cci1, DADA_CCI1_SIZE); }
        PUCHAR csid0 = MapMmio(DADA_CSID0_PHYS, DADA_CSID0_SIZE, TRUE);
        if (csid0) { out->Csid0Version = Rd32(csid0, 0u); MmUnmapIoSpace(csid0, DADA_CSID0_SIZE); }
        PUCHAR tfe0 = MapMmio(DADA_TFE0_PHYS, DADA_TFE0_SIZE, TRUE);
        if (tfe0) { out->Tfe0Version = Rd32(tfe0, 0u); MmUnmapIoSpace(tfe0, DADA_TFE0_SIZE); }
    }
    if (gPowerLock != NULL) WdfWaitLockRelease(gPowerLock);

    /* Read-only Apps SMMU audit (never writes 0x15000000, synchronized with shared platform lock) */
    ULONG smmu_gfsr = 0u, smmu_s2cr_1800 = MAXULONG;
    ULONG smmu_cb_fsr = 0u, smmu_cb_far = 0u, smmu_cb_fsynr0 = 0u;
    ULONG smmu_cb0_sctlr = 0u, smmu_cb0_actlr = 0u, smmu_cb0_cbar = 0u, smmu_cb0_cba2r = 0u, smmu_cb0_tcr = 0u;
    PLATFORM_LOCK_GUARD guard = {0};
    if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
        PUCHAR smmu = MapMmio(DADA_APPS_SMMU_PHYS, DADA_APPS_SMMU_SIZE, TRUE);
        if (smmu) {
            out->SmmuId0 = Rd32(smmu, 0x20u);
            out->SmmuId1 = Rd32(smmu, 0x24u);
            ULONG slots = out->SmmuId0 & 0xFFu;
            if (slots > 128u) slots = 128u;
            ULONG gfsr = Rd32(smmu, 0x48u);
            ULONG gfsynr0 = Rd32(smmu, 0x50u);
            ULONG gfsynr1 = Rd32(smmu, 0x54u);
            smmu_gfsr = gfsr;
            BOOLEAN has_icp0 = FALSE, has_icp_nrt = FALSE, has_icp1 = FALSE;
            BOOLEAN has_cdm = FALSE, has_jpeg = FALSE, has_ofe = FALSE;
            for (ULONG i = 0; i < slots; i++) {
                ULONG smr = Rd32(smmu, 0x800u + i * 4u);
                if (!(smr & 0x80000000u)) continue;
                ULONG s2cr = Rd32(smmu, 0xC00u + i * 4u);
                ULONG s2cr_type = (s2cr >> 16) & 3u; /* 0 = translation (emulated-bypass CB), 1 = bypass, 2 = fault */
                BOOLEAN s2cr_ok = (s2cr_type == 0u || s2cr_type == 1u);
                ULONG sid = smr & 0x7FFFu, mask = (smr >> 16) & 0x7FFFu;
                if (((sid ^ 0x1C00u) & ~mask) == 0u && s2cr_ok) out->SmmuIfeRouteFound = 1u;
                if (((sid ^ 0x1820u) & ~mask) == 0u && s2cr_ok) has_icp0 = TRUE;
                if (((sid ^ 0x1800u) & ~mask) == 0u && ((sid ^ 0x1840u) & ~mask) == 0u &&
                    ((sid ^ 0x1880u) & ~mask) == 0u && ((sid ^ 0x18C0u) & ~mask) == 0u && s2cr_ok) {
                    has_icp_nrt = TRUE;
                    smmu_s2cr_1800 = s2cr;
                }
                if (((sid ^ 0x1980u) & ~mask) == 0u && s2cr_ok) has_icp1 = TRUE;
                if (((sid ^ 0x1860u) & ~mask) == 0u && s2cr_ok) has_cdm = TRUE;
                if (((sid ^ 0x18A0u) & ~mask) == 0u && s2cr_ok) has_jpeg = TRUE;
                if (((sid ^ 0x18E0u) & ~mask) == 0u && s2cr_ok) has_ofe = TRUE;
            }
            if (smmu_s2cr_1800 != MAXULONG && (smmu_s2cr_1800 & 0x30000u) == 0u) {
                ULONG bank = smmu_s2cr_1800 & 0xFFu;
                ULONG shift = (out->SmmuId1 & 0x80000000u) ? 16u : 12u;
                ULONG pages = 1u << (((out->SmmuId1 >> 28) & 7u) + 1u);
                ULONGLONG gr1_phys = DADA_APPS_SMMU_PHYS + (1ULL << shift);
                ULONGLONG cb_phys  = DADA_APPS_SMMU_PHYS + ((ULONGLONG)pages << shift) + ((ULONGLONG)bank << shift);
                if (bank < 64u) {
                    PUCHAR gr1 = MapMmio(gr1_phys, 0x1000u, TRUE);
                    if (gr1) {
                        smmu_cb0_cbar  = Rd32(gr1, bank * 4u);
                        smmu_cb0_cba2r = Rd32(gr1, 0x800u + bank * 4u);
                        MmUnmapIoSpace(gr1, 0x1000u);
                    }
                    PUCHAR cb = MapMmio(cb_phys, 0x1000u, TRUE);
                    if (cb) {
                        smmu_cb0_sctlr = Rd32(cb, 0x00u);
                        smmu_cb0_actlr = Rd32(cb, 0x04u);
                        smmu_cb0_tcr   = Rd32(cb, 0x30u);
                        smmu_cb_fsr    = Rd32(cb, 0x58u);
                        smmu_cb_far    = Rd32(cb, 0x60u);
                        smmu_cb_fsynr0 = Rd32(cb, 0x68u);
                        MmUnmapIoSpace(cb, 0x1000u);
                    }
                }
            }
            out->SmmuIcpRouteFound = (has_icp0 && has_icp_nrt && has_icp1 && has_cdm && has_ofe) ? 1u : 0u;
            if (!out->SmmuIcpRouteFound || !has_jpeg || gfsr != 0u) {
                DbgPrint("dada_isp: smmu audit icp0=%u nrt=%u icp1=%u cdm=%u jpeg=%u ofe=%u ife=%u gfsr=0x%08x syn0=0x%08x syn1=0x%08x\n",
                         has_icp0 ? 1u : 0u, has_icp_nrt ? 1u : 0u, has_icp1 ? 1u : 0u,
                         has_cdm ? 1u : 0u, has_jpeg ? 1u : 0u, has_ofe ? 1u : 0u,
                         out->SmmuIfeRouteFound, gfsr, gfsynr0, gfsynr1);
            }
            MmUnmapIoSpace(smmu, DADA_APPS_SMMU_SIZE);
        }
        (VOID)PlatformLockRelease(&guard);
    }

    for (ULONG i = 0; i < 2u; i++) {
        if (gHfiLocks[i] != NULL) WdfWaitLockAcquire(gHfiLocks[i], NULL);
        if (gCores[i].Booted && gCores[i].SharedVa) CaptureCoreDebugLog(&gCores[i]);
        out->Core[i] = gCores[i].State;
        if (gHfiLocks[i] != NULL) WdfWaitLockRelease(gHfiLocks[i]);
        out->Core[i].PasId = gCores[i].PasId;
        out->Core[i].CarveoutPhys = gCores[i].CarveoutPhys;
        out->Core[i].CarveoutSize = gCores[i].CarveoutSize;
        out->Core[i].CarveoutReservedOk = IsCarveoutReserved(gCores[i].CarveoutPhys, gCores[i].CarveoutSize) ? 1u : 0u;
    }

    if (have_bus_diag) {
        ISP_SMMU_CB_FAULT_REPLY snap_cb63, snap_cb62;
        RtlZeroMemory(&snap_cb63, sizeof(snap_cb63));
        RtlZeroMemory(&snap_cb62, sizeof(snap_cb62));
        const BOOLEAN have_dual_cb = NT_SUCCESS(SmmuQueryDualCbFaults(FALSE, &snap_cb63, &snap_cb62));

        DbgPrint("dada_isp: hw nrtAxi=0x%08x rtAxi=0x%08x pll1=0x%08x pll2=0x%08x ipeRcg=0x%08x ofeRcg=0x%08x ipe=%08x/%08x/%08x ofe=%08x/%08x qtbSf=%08x/%08x sfAxi=%08x hfClk=%08x nrtErr=%08x/%08x/%08x qos=%08x/%08x gfsr=%08x s2cr1800=%08x crm=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x\n",
                 nrt_axi, rt_axi, pll1_mode, pll2_mode, ipe_rcg_cfg, ofe_rcg_cfg,
                 ipe_nps_cbcr, ipe_pps_cbcr, ipe_nrt_cbcr, ofe_main_cbcr, ofe_nrt_cbcr,
                 qtb_sf_clk, qtb_sf_gds, gcc_sf_axi, qtb_hf_clk,
                 snap_nrt.ErrVld, snap_nrt.ErrLog[0], snap_nrt.ErrLog[1],
                 (ULONG)qos0_st, (ULONG)qos1_st, smmu_gfsr, smmu_s2cr_1800,
                 crm_dom_cfg[0] & 0xFFFFu, crm_dom_cfg[1] & 0xFFFFu, crm_dom_cfg[2] & 0xFFFFu, crm_dom_cfg[3] & 0xFFFFu,
                 crm_dom_cfg[4] & 0xFFFFu, crm_dom_cfg[5] & 0xFFFFu, crm_dom_cfg[6] & 0xFFFFu, crm_dom_cfg[7] & 0xFFFFu);
        DbgPrint("dada_isp: hw2 gdscr=%08x/%08x niu=%08x/%08x/%08x ipePwr=%08x/%08x ofePwr=%08x/%08x tbu=%08x/%08x/%08x/%08x atos=%08x,%08x cb=%u:%08x/%08x/%08x,%u:%08x/%08x/%08x ovl=%u bcm=%08x/%08x/%08x/%08x crmP=%08x fsr=%08x/%08x/%08x\n",
                 ipe_gdscr, ofe_gdscr, nrt_niu_5638, nrt_niu_4a88, nrt_niu_6838,
                 ipe_pwr_st, ipe_pwr_ctrl, ofe_pwr_st, ofe_pwr_ctrl,
                 (ULONG)sf_tbu_st, (ULONG)ofe_tbu_st, (ULONG)ipe_tbu_st, (ULONG)hf_tbu_st,
                 (ULONG)sf_tbu_s[4], (ULONG)hf_tbu_s[4],
                 have_dual_cb ? snap_cb63.CbIndex : 0u, snap_cb63.Sctlr, snap_cb63.Fsr, (ULONG)snap_cb63.Far,
                 have_dual_cb ? snap_cb62.CbIndex : 0u, snap_cb62.Sctlr, snap_cb62.Fsr, (ULONG)snap_cb62.Far,
                 have_dual_cb ? snap_cb63.OverlappingSmrCount : 0u,
                 bcm_after[0], bcm_after[1], bcm_after[2], bcm_after[3],
                 crm_perf_packed, smmu_cb_fsr, smmu_cb_far, smmu_cb_fsynr0);

        /* Persist snapshot hardware diagnostics to disk (PASSIVE_LEVEL, outside locks) */
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            CHAR dbuf[1536];
            ULONG dpos = 0u;
            const ULONG dcap = sizeof(dbuf);
            TraceAppendStr(dbuf, dcap, &dpos, "nrtAxi="); TraceAppendHex32(dbuf, dcap, &dpos, nrt_axi);
            TraceAppendStr(dbuf, dcap, &dpos, " rtAxi="); TraceAppendHex32(dbuf, dcap, &dpos, rt_axi);
            TraceAppendStr(dbuf, dcap, &dpos, " pll1="); TraceAppendHex32(dbuf, dcap, &dpos, pll1_mode);
            TraceAppendStr(dbuf, dcap, &dpos, " pll2="); TraceAppendHex32(dbuf, dcap, &dpos, pll2_mode);
            TraceAppendStr(dbuf, dcap, &dpos, " gdscr="); TraceAppendHex32(dbuf, dcap, &dpos, ipe_gdscr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ofe_gdscr);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\nipePwr="); TraceAppendHex32(dbuf, dcap, &dpos, ipe_pwr_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ipe_pwr_ctrl);
            TraceAppendStr(dbuf, dcap, &dpos, " ofePwr="); TraceAppendHex32(dbuf, dcap, &dpos, ofe_pwr_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ofe_pwr_ctrl);
            TraceAppendStr(dbuf, dcap, &dpos, " ipeClk="); TraceAppendHex32(dbuf, dcap, &dpos, ipe_nps_cbcr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ipe_pps_cbcr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ipe_nrt_cbcr);
            TraceAppendStr(dbuf, dcap, &dpos, " ofeClk="); TraceAppendHex32(dbuf, dcap, &dpos, ofe_main_cbcr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ofe_nrt_cbcr);
            TraceAppendStr(dbuf, dcap, &dpos, " rcg="); TraceAppendHex32(dbuf, dcap, &dpos, ipe_rcg_cfg);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, ofe_rcg_cfg);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\nqos="); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)qos0_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)qos1_st);
            TraceAppendStr(dbuf, dcap, &dpos, " tbu="); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)sf_tbu_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)ofe_tbu_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)ipe_tbu_st);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, (ULONG)hf_tbu_st);
            TraceAppendStr(dbuf, dcap, &dpos, " qtbSf="); TraceAppendHex32(dbuf, dcap, &dpos, qtb_sf_clk);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, qtb_sf_gds);
            TraceAppendStr(dbuf, dcap, &dpos, " sfAxi="); TraceAppendHex32(dbuf, dcap, &dpos, gcc_sf_axi);
            TraceAppendStr(dbuf, dcap, &dpos, " hfClk="); TraceAppendHex32(dbuf, dcap, &dpos, qtb_hf_clk);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\nbcm="); TraceAppendHex32(dbuf, dcap, &dpos, bcm_after[0]);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, bcm_after[1]);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, bcm_after[2]);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, bcm_after[3]);
            TraceAppendStr(dbuf, dcap, &dpos, " vclk="); TraceAppendHex32(dbuf, dcap, &dpos, vclk_smmu);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, vclk_tcu);
            TraceAppendStr(dbuf, dcap, &dpos, " vgds="); TraceAppendHex32(dbuf, dcap, &dpos, vgds_smmu);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, vgds_tcu);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, vgds_hf);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\nniu="); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_5638);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_4a88);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6838);
            TraceAppendStr(dbuf, dcap, &dpos, " ofeNiu="); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6438);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6448);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6508);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6e38);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, nrt_niu_6e48);
            TraceAppendStr(dbuf, dcap, &dpos, " nrtErr="); TraceAppendHex32(dbuf, dcap, &dpos, snap_nrt.ErrVld);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, snap_nrt.ErrLog[0]);
            TraceAppendStr(dbuf, dcap, &dpos, " gfsr="); TraceAppendHex32(dbuf, dcap, &dpos, smmu_gfsr);
            TraceAppendStr(dbuf, dcap, &dpos, " s2cr1800="); TraceAppendHex32(dbuf, dcap, &dpos, smmu_s2cr_1800);
            TraceAppendStr(dbuf, dcap, &dpos, " fsr="); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb_fsr);
            TraceAppendStr(dbuf, dcap, &dpos, " cb0="); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb0_sctlr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb0_actlr);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb0_cbar);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb0_cba2r);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, smmu_cb0_tcr);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\ncamnocSrc="); TraceAppendHex32(dbuf, dcap, &dpos, camnoc_rcg_cmd);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, camnoc_rcg_cfg);
            TraceAppendStr(dbuf, dcap, &dpos, " mnocSf="); TraceAppendHex32(dbuf, dcap, &dpos, mnoc_2b008);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, mnoc_2c008);
            TraceAppendStr(dbuf, dcap, &dpos, "/"); TraceAppendHex32(dbuf, dcap, &dpos, mnoc_2d008);
            TraceAppendStr(dbuf, dcap, &dpos, "\r\n");
            TraceAppendStr(dbuf, dcap, &dpos, "nrtQosDiff="); TraceAppendHex32(dbuf, dcap, &dpos, qos_diff);
            TraceAppendStr(dbuf, dcap, &dpos, " icp1Trans=untouched");
            TraceAppendStr(dbuf, dcap, &dpos, " vcd012678=");
            for (ULONG i = 0; i < RTL_NUMBER_OF(vcd); i++) {
                if (i) TraceAppendStr(dbuf, dcap, &dpos, "/");
                TraceAppendHex32(dbuf, dcap, &dpos, vcd[i]);
            }
            TraceAppendStr(dbuf, dcap, &dpos, "\r\n");
            if (dpos > 0u) {
                (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\snapshot_diag.txt",
                                      (const UCHAR *)dbuf, dpos);
            }
        }
    } else if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        /* Run 19: bus-off baseline (pre boot-icp / post shutdown). Only the read-only Apps SMMU audit
         * values gathered above are reported; no CAMCC/CPAS/CAMNOC register is touched here. */
        CHAR bbuf[384];
        ULONG bpos = 0u;
        const ULONG bcap = sizeof(bbuf);
        TraceAppendStr(bbuf, bcap, &bpos, "busActive=0 camccClocked=");
        TraceAppendHex32(bbuf, bcap, &bpos, camcc_clocked ? 1u : 0u);
        TraceAppendStr(bbuf, bcap, &bpos, " topRef=");
        TraceAppendHex32(bbuf, bcap, &bpos, gTopPower.RefCount);
        TraceAppendStr(bbuf, bcap, &bpos, " gfsr="); TraceAppendHex32(bbuf, bcap, &bpos, smmu_gfsr);
        TraceAppendStr(bbuf, bcap, &bpos, " s2cr1800="); TraceAppendHex32(bbuf, bcap, &bpos, smmu_s2cr_1800);
        TraceAppendStr(bbuf, bcap, &bpos, " fsr="); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb_fsr);
        TraceAppendStr(bbuf, bcap, &bpos, " far="); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb_far);
        TraceAppendStr(bbuf, bcap, &bpos, " cb0="); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb0_sctlr);
        TraceAppendStr(bbuf, bcap, &bpos, "/"); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb0_actlr);
        TraceAppendStr(bbuf, bcap, &bpos, "/"); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb0_cbar);
        TraceAppendStr(bbuf, bcap, &bpos, "/"); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb0_cba2r);
        TraceAppendStr(bbuf, bcap, &bpos, "/"); TraceAppendHex32(bbuf, bcap, &bpos, smmu_cb0_tcr);
        TraceAppendStr(bbuf, bcap, &bpos, " booted=");
        TraceAppendHex32(bbuf, bcap, &bpos, (gCores[0].Booted ? 1u : 0u) | (gCores[1].Booted ? 2u : 0u));
        TraceAppendStr(bbuf, bcap, &bpos, " icp1Trans=untouched\r\n");
        if (bpos > 0u) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\snapshot_diag.txt",
                                  (const UCHAR *)bbuf, bpos);
        }
    }
}

/* PAS metadata goes to SCM only. All HFI, CDM and frame buffers go here. */
static PUCHAR AllocateIcpDma(ULONG bytes, MEMORY_CACHING_TYPE cache) {
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    low.QuadPart = DADA_ICP_DMA_BEGIN;
    high.QuadPart = DADA_ICP_DMA_END - 1ULL;
    if (!DadaIcpDmaFits(DADA_ICP_DMA_BEGIN, bytes)) return NULL;
    PUCHAR va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(bytes, low, high, bound, cache);
    if (va && !DadaIcpDmaFits((ULONGLONG)MmGetPhysicalAddress(va).QuadPart, bytes)) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, cache);
        return NULL;
    }
    return va;
}

/* ---- Single ICP Core PAS Boot + CSR Handshake ---- */
static NTSTATUS BootOneIcpCore(ISP_CORE_RUNTIME *core, BOOLEAN set_remstate) {
    DADA_ISP_CORE_STATE *st = &core->State;
    RtlZeroMemory(st, sizeof(*st));
    st->PasId = core->PasId;
    st->CarveoutPhys = core->CarveoutPhys;
    st->CarveoutSize = core->CarveoutSize;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    if (core->HwWedged) {
        st->NtStatus = STATUS_DEVICE_HARDWARE_ERROR;
        return st->NtStatus;
    }
    core->LastNrtErrSeen = FALSE;
    core->LastNrtErrPtype = 0u;
    core->LastNrtErrVld = 0u;
    core->LastNrtErrLog0 = 0u;
    core->LastNrtErrLog1 = 0u;
    if (core->Booted) {
        /* Cleanly shut down a previously booted core before PAS_INIT_IMAGE to prevent pfaultInfo 0x2100 */
        if (core->RemoteStateSet) {
            (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
            core->RemoteStateSet = FALSE;
        }
        (VOID)ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, st);
        DadaIspIcpBusRelease();
        core->Booted = FALSE;
        core->SysInitDone = FALSE;
        core->UbwcCfgDone = FALSE;
        core->ActiveOfeHandle = 0u;
        core->ActiveIpeHandle = 0u;
    }

    st->Step = 1u;
    st->CarveoutReservedOk = IsCarveoutReserved(core->CarveoutPhys, core->CarveoutSize) ? 1u : 0u;
    if (!st->CarveoutReservedOk) {
        st->NtStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        return st->NtStatus;
    }

    /* Read .mdt header & validate ELF32 Xtensa segments against 8 MiB carveout.
     * Search order: external C:\ProgramData\Dada\Isp\firmware\ -> DadaFirmware (%13%\isp\firmware\) -> own %13%\firmware\. */
    st->Step = 2u;
    WCHAR pkg_prefix[DADA_PKG_DIR_MAX_CHARS];
    WCHAR path[320];
    const WCHAR *fw_prefix = core->FwPrefix;
    FormatSegPath(path, RTL_NUMBER_OF(path), fw_prefix, 0u, TRUE);
    if (!DadaPkgDirFileExists(path) &&
        DadaFwDirBuildPath(core->CoreIndex == 0u ? L"isp\\firmware\\CAMERA_ICP" : L"isp\\firmware\\CAMERA_ICP_1",
                           pkg_prefix, RTL_NUMBER_OF(pkg_prefix))) {
        FormatSegPath(path, RTL_NUMBER_OF(path), pkg_prefix, 0u, TRUE);
        if (DadaPkgDirFileExists(path)) {
            fw_prefix = pkg_prefix;
        }
    }
    if (fw_prefix == core->FwPrefix && !DadaPkgDirFileExists(path) &&
        DadaPkgDirBuildPath(core->CoreIndex == 0u ? L"firmware\\CAMERA_ICP" : L"firmware\\CAMERA_ICP_1",
                            pkg_prefix, RTL_NUMBER_OF(pkg_prefix))) {
        FormatSegPath(path, RTL_NUMBER_OF(path), pkg_prefix, 0u, TRUE);
        if (DadaPkgDirFileExists(path)) {
            fw_prefix = pkg_prefix;
        }
    }
    FormatSegPath(path, RTL_NUMBER_OF(path), fw_prefix, 0u, TRUE);
    PUCHAR mdt = NULL;
    ULONG mdt_sz = 0;
    NTSTATUS status = ReadKernelFile(path, &mdt, &mdt_sz, 0x40000u);
    if (!NT_SUCCESS(status)) {
        st->NtStatus = status;
        return status;
    }

    DADA_ICP_ELF_SUMMARY elf = {0};
    if (DadaIspValidateElfHeader(mdt, mdt_sz, core->CarveoutSize, &elf) != 0) {
        ExFreePoolWithTag(mdt, 'fIsD');
        st->NtStatus = STATUS_INVALID_IMAGE_FORMAT;
        return st->NtStatus;
    }

    /* Allocate 4KB-aligned NonCached metadata buffer (<4 GiB) for PAS_INIT_IMAGE */
    st->Step = 3u;
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    high.QuadPart = MAXULONG;
    ULONG meta_alloc = (mdt_sz + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PUCHAR meta_va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(meta_alloc, low, high, bound, MmNonCached);
    if (!meta_va) {
        ExFreePoolWithTag(mdt, 'fIsD');
        st->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return st->NtStatus;
    }
    RtlZeroMemory(meta_va, meta_alloc);
    RtlCopyMemory(meta_va, mdt, mdt_sz);
    KeMemoryBarrier();

    /* Step 4: PAS_INIT_IMAGE (0x42000201) */
    st->Step = 4u;
    status = ScmCall(QCOM_SCM_FN_PAS_INIT_IMAGE, 0x82u,
                     core->PasId, (ULONGLONG)MmGetPhysicalAddress(meta_va).QuadPart, 0, st);
    if (!NT_SUCCESS(status)) {
        MmFreeContiguousMemorySpecifyCache(meta_va, meta_alloc, MmNonCached);
        ExFreePoolWithTag(mdt, 'fIsD');
        st->NtStatus = status;
        return status;
    }

    /* Step 5: PAS_MEM_SETUP (0x42000202) */
    st->Step = 5u;
    status = ScmCall(QCOM_SCM_FN_PAS_MEM_SETUP, 3u,
                     core->PasId, core->CarveoutPhys, core->CarveoutSize, st);
    if (!NT_SUCCESS(status)) {
        MmFreeContiguousMemorySpecifyCache(meta_va, meta_alloc, MmNonCached);
        ExFreePoolWithTag(mdt, 'fIsD');
        st->NtStatus = status;
        return status;
    }

    /* Step 6: Map WC firmware carveout, zero, load every PT_LOAD segment .bXX, unmap before AUTH */
    st->Step = 6u;
    PHYSICAL_ADDRESS cpa;
    cpa.QuadPart = (LONGLONG)core->CarveoutPhys;
    PUCHAR ram = (PUCHAR)MmMapIoSpaceEx(cpa, core->CarveoutSize, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!ram) {
        MmFreeContiguousMemorySpecifyCache(meta_va, meta_alloc, MmNonCached);
        ExFreePoolWithTag(mdt, 'fIsD');
        st->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return st->NtStatus;
    }
    RtlZeroMemory(ram, core->CarveoutSize);

    const DADA_ICP_ELF32_EHDR *eh = (const DADA_ICP_ELF32_EHDR *)mdt;
    for (ULONG i = 0; i < eh->phnum && NT_SUCCESS(status); i++) {
        const DADA_ICP_ELF32_PHDR *ph = (const DADA_ICP_ELF32_PHDR *)(mdt + eh->phoff + i * eh->phentsize);
        if (ph->type != 1u || ph->memsz == 0u || ((ph->flags >> 24) & 7u) == 2u) continue;
        if (ph->filesz == 0u) continue;
        ULONG rel_off = ph->paddr - elf.min_paddr;
        if ((ULONGLONG)rel_off + ph->filesz > core->CarveoutSize) {
            status = STATUS_INVALID_IMAGE_FORMAT;
            break;
        }
        FormatSegPath(path, RTL_NUMBER_OF(path), fw_prefix, i, FALSE);
        PUCHAR seg = NULL;
        ULONG seg_sz = 0;
        status = ReadKernelFile(path, &seg, &seg_sz, ph->filesz);
        if (NT_SUCCESS(status)) {
            if (seg_sz != ph->filesz) status = STATUS_INVALID_IMAGE_FORMAT;
            else {
                RtlCopyMemory(ram + rel_off, seg, seg_sz);
                st->LoadedSegments++;
                st->LoadedBytes += seg_sz;
            }
            ExFreePoolWithTag(seg, 'fIsD');
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(ram, core->CarveoutSize);
    MmFreeContiguousMemorySpecifyCache(meta_va, meta_alloc, MmNonCached);
    ExFreePoolWithTag(mdt, 'fIsD');
    if (!NT_SUCCESS(status)) {
        st->NtStatus = status;
        return status;
    }

    /* Step 7: Allocate 2 MiB NonCached HFI shared region & program ICP v2.1 CSR */
    st->Step = 7u;
    if (!core->SharedVa) {
        core->SharedVa = AllocateIcpDma(DADA_HFI_SHARED_TOTAL_BYTES, MmNonCached);
        if (!core->SharedVa) {
            st->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
            return st->NtStatus;
        }
        core->SharedPa = MmGetPhysicalAddress(core->SharedVa);
    }
    if (DadaHfiInitSharedRegion(core->SharedVa, DADA_HFI_SHARED_TOTAL_BYTES,
                                (ULONG)core->SharedPa.QuadPart, &core->HfiLayout) != 0) {
        st->NtStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        return st->NtStatus;
    }

    /* Step 8: Acquire full SM8750 Camera Bus (TopPower + SMMU camera SIDs + BCM + CRM + CPAS + CAMNOC AXI),
     * then run PAS_AUTH_AND_RESET (0x42000205) */
    st->Step = 8u;
    status = DadaIspIcpBusAcquire();
    if (!NT_SUCCESS(status)) {
        st->NtStatus = status;
        return status;
    }
    status = ScmCall(QCOM_SCM_FN_PAS_AUTH_AND_RESET, 1u, core->PasId, 0, 0, st);
    if (!NT_SUCCESS(status)) {
        DadaIspIcpBusRelease();
        st->NtStatus = status;
        return status;
    }
    core->RemoteStateSet = FALSE;
    if (set_remstate) {
        if (NT_SUCCESS(ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 1u, core->PasId, 0, NULL))) {
            core->RemoteStateSet = TRUE;
        }
    }

    /* Run 18 control: retain the Run 17 DMA and VCD votes. Leave the
     * ICP1 NRT translation bank untouched across boot, snapshot and teardown. */
    st->Step = 9u;
    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    status = csr ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
    if (csr) {
        Wr32(csr, ICP_CSR_CORE_CFG, 0x10u);
    }
    if (!NT_SUCCESS(status)) {
        if (csr) MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        if (core->RemoteStateSet) {
            (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
            core->RemoteStateSet = FALSE;
        }
        if (NT_SUCCESS(ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, st)))
            DadaIspIcpBusRelease();
        else
            core->HwWedged = TRUE;
        st->NtStatus = status;
        return status;
    }
    Wr32(csr, ICP_CSR_NOC_QOS, 0x808u);
    Wr32(csr, ICP_CSR_STANDBY_CTL, 0x200u);
    /* Program full SM8750 HFI CSR set (non-overlapping FWUNCACHED + SHARED + SEC_HEAP + DEVICE) */
    Wr32(csr, ICP_CSR_QTBL_OFFSET,        core->HfiLayout.base_iova + core->HfiLayout.qtbl_offset);
    Wr32(csr, ICP_CSR_SFR_BUF_ADDR,       core->HfiLayout.sfr_iova);
    Wr32(csr, ICP_CSR_SHARED_MEM_ADDR,    core->HfiLayout.shared_mem_iova);
    Wr32(csr, ICP_CSR_SHARED_MEM_SIZE,    core->HfiLayout.shared_mem_bytes);
    Wr32(csr, ICP_CSR_UNCACHED_MEM_ADDR,  core->HfiLayout.sec_heap_iova);
    Wr32(csr, ICP_CSR_UNCACHED_MEM_SIZE,  core->HfiLayout.sec_heap_bytes);
    Wr32(csr, ICP_CSR_QDSS_ADDR,          core->HfiLayout.qdss_iova);
    Wr32(csr, ICP_CSR_QDSS_SIZE,          core->HfiLayout.qdss_bytes);
    Wr32(csr, 0x054u,                     0u); /* IO_REGION_IOVA */
    Wr32(csr, 0x058u,                     0u); /* IO_REGION_SIZE */
    Wr32(csr, 0x05Cu,                     0u); /* IO2_REGION_IOVA */
    Wr32(csr, 0x060u,                     0u); /* IO2_REGION_SIZE */
    Wr32(csr, ICP_CSR_UNCACHED_COMB_ADDR, core->HfiLayout.fw_uncached_iova);
    Wr32(csr, ICP_CSR_UNCACHED_COMB_SIZE, core->HfiLayout.fw_uncached_bytes);
    Wr32(csr, ICP_CSR_DEVICE_COMB_ADDR,   0x01F4A000u); /* SM8750 synx/ipc hwmutex */
    Wr32(csr, ICP_CSR_DEVICE_COMB_SIZE,   0x00002000u);
    Wr32(csr, ICP_CSR_HOST_INIT_REQ,      1u);

    /* Wait for firmware init response (1 = success, 2 = failed) */
    const ULONGLONG init_deadline = KeQueryInterruptTime() + 5000000ULL; /* 500ms */
    ULONG init_resp = 0u;
    while (KeQueryInterruptTime() < init_deadline) {
        init_resp = Rd32(csr, ICP_CSR_ICP_INIT_RESP);
        if (init_resp != 0u) break;
        SleepUs(200u);
    }
    if (init_resp == 1u) {
        Wr32(csr, ICP_CSR_OB_IRQ_MASK, ICP_V2_1_OB_IRQ_ENABLE_BITS);
        status = STATUS_SUCCESS;
    } else {
        status = (init_resp == 2u) ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
    }

    st->HfiVersion    = Rd32(csr, ICP_CSR_HFI_VERSION);
    st->ApiVersion    = Rd32(csr, ICP_CSR_API_VERSION);
    st->HostInitReq   = Rd32(csr, ICP_CSR_HOST_INIT_REQ);
    st->IcpInitResp   = init_resp;
    st->SharedMemIova = Rd32(csr, ICP_CSR_SHARED_MEM_ADDR);
    st->SharedMemSize = Rd32(csr, ICP_CSR_SHARED_MEM_SIZE);
    st->QtblOffset    = Rd32(csr, ICP_CSR_QTBL_OFFSET);
    st->Reserved      = Rd32(csr, ICP_CSR_PFAULT_INFO);
    MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);

    /* Capture Xtensa firmware DBG_Q logs (IcpDiagLogF) or SFR message */
    CaptureCoreDebugLog(core);

    if (!NT_SUCCESS(status)) {
        if (status == STATUS_IO_TIMEOUT) {
            core->HwWedged = TRUE;
        }
        if (!core->HwWedged) {
            /* Immediately shut down failed ICP core so its internal WDT0 can never fire later */
            if (core->RemoteStateSet) {
                (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
                core->RemoteStateSet = FALSE;
            }
            (VOID)ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, st);
            DadaIspIcpBusRelease();
            core->Booted = FALSE;
            st->Booted = 0u;
        } else {
            core->Booted = TRUE;
            core->SysInitDone = FALSE;
            core->UbwcCfgDone = FALSE;
            st->Booted = 1u;
        }
        st->Step = 10u;
        st->NtStatus = status;
        return status;
    }

    core->Booted = TRUE;
    core->SysInitDone = FALSE;
    core->UbwcCfgDone = FALSE;
    core->HwWedged = FALSE;
    core->UnsafeToTeardown = FALSE;
    core->ActiveOfeHandle = 0u;
    core->ActiveIpeHandle = 0u;
    st->Booted = 1u;
    st->Step = 10u;
    st->NtStatus = status;
    return status;
}

static NTSTATUS BootIcpInternal(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (InterlockedCompareExchange(&gIspBusy, 1, 0) != 0) {
        reply->OverallStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    const BOOLEAN set_remstate = ((core_mask & 0x80000000u) != 0u);
    const ULONG eff_mask = core_mask & ~0x80000000u;
    NTSTATUS overall = STATUS_SUCCESS;
    if (eff_mask == DADA_ISP_CORE_ICP0 || eff_mask == DADA_ISP_CORE_BOTH) {
        NTSTATUS s0 = BootOneIcpCore(&gCores[0], set_remstate);
        if (!NT_SUCCESS(s0)) overall = s0;
    }
    if (eff_mask == DADA_ISP_CORE_ICP1 || eff_mask == DADA_ISP_CORE_BOTH) {
        NTSTATUS s1 = BootOneIcpCore(&gCores[1], set_remstate);
        if (!NT_SUCCESS(s1) && NT_SUCCESS(overall)) overall = s1;
    }
    reply->Core[0] = gCores[0].State;
    reply->Core[1] = gCores[1].State;
    reply->OverallStatus = overall;

    InterlockedExchange(&gIspBusy, 0);
    return overall;
}

NTSTATUS DadaIspBootIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (gStream.Active) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        RtlZeroMemory(reply, sizeof(*reply));
        reply->Size = sizeof(*reply);
        reply->Abi = DADA_ISP_ABI_VERSION;
        reply->OverallStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }
    NTSTATUS st = BootIcpInternal(core_mask, reply);
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    return st;
}

NTSTATUS DadaIspHfiPing(_In_ const DADA_ISP_PING_REQ *req, _Out_ DADA_ISP_PING_REPLY *reply) {
    /* Copy req before zeroing reply because METHOD_BUFFERED aliases input & output buffers */
    const DADA_ISP_PING_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    if (in_req.CoreIndex > 1u) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    reply->CoreIndex = in_req.CoreIndex;

    ISP_CORE_RUNTIME *core = &gCores[in_req.CoreIndex];
    if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockAcquire(gHfiLocks[in_req.CoreIndex], NULL);
    if (core->HwWedged) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_DEVICE_HARDWARE_ERROR;
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    if (!core->Booted || !core->SharedVa) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    /* On SM8750 ICP v2.1, HOST2ICPINT (+0x300) and OB_IRQ (+0x200..+0x210) live inside icp_csr */
    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* 1. Enqueue HFI_CMD_SYS_INIT (once per boot) + HFI_CMD_SYS_PING and ring CSR +0x300 doorbell */
    reply->Step = 1u;
    if (!core->SysInitDone) {
        DADA_HFI_PKT_SYS_INIT init_cmd;
        DadaHfiBuildSysInit(&init_cmd);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &init_cmd, sizeof(init_cmd)) != 0) {
            MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
            if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
            reply->NtStatus = STATUS_IO_DEVICE_ERROR;
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
    }

    DADA_HFI_PKT_SYS_PING ping_cmd;
    DadaHfiBuildSysPing(&ping_cmd, in_req.ClientData);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &ping_cmd, sizeof(ping_cmd)) != 0) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_IO_DEVICE_ERROR;
        return STATUS_IO_DEVICE_ERROR;
    }
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

    /* 2. Poll HFI message queue for INIT_DONE and PING_ACK (re-ring doorbell periodically if driverTask was still finishing init) */
    reply->Step = 2u;
    ULONG timeout_ms = (in_req.TimeoutMs >= 50u && in_req.TimeoutMs <= 5000u) ? in_req.TimeoutMs : 1500u;
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_ms * 10000ULL;
    ULONGLONG next_ring = KeQueryInterruptTime() + 1000000ULL; /* 100ms */
    NTSTATUS status = STATUS_IO_TIMEOUT;
    UCHAR msg_buf[256];
    DADA_HFI_Q_HDR *cmd_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_CMD_INDEX);
    DADA_HFI_Q_HDR *msg_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_MSG_INDEX);

    while (KeQueryInterruptTime() < deadline) {
        ULONG ob_irq = Rd32(csr, ICP_CSR_OB_IRQ_STATUS);
        if (ob_irq) {
            Wr32(csr, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
            Wr32(csr, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
        }
        uint32_t got = 0;
        int rc = DadaHfiQueueRead(core->SharedVa, DADA_HFI_Q_MSG_INDEX, msg_buf, sizeof(msg_buf), &got);
        if (rc == 0 && got >= 8u) {
            ULONG ptype = *(const ULONG *)(msg_buf + 4u);
            if (ptype == DADA_HFI_MSG_SYS_INIT_DONE && got >= 12u) {
                reply->InitDoneError = *(const ULONG *)(msg_buf + 8u);
                if (reply->InitDoneError == 0u) core->SysInitDone = TRUE;
            } else if (ptype == DADA_HFI_MSG_SYS_PING_ACK && got >= sizeof(DADA_HFI_PKT_SYS_PING_ACK)) {
                const DADA_HFI_PKT_SYS_PING_ACK *ack = (const DADA_HFI_PKT_SYS_PING_ACK *)msg_buf;
                reply->PingReplyType = ack->packet_type;
                reply->EchoClientData = ack->client_data;
                status = (ack->client_data == in_req.ClientData) ? STATUS_SUCCESS : STATUS_DATA_ERROR;
                break;
            } else if (reply->PingReplyType == 0u) {
                reply->PingReplyType = ptype;
            }
        } else {
            ULONGLONG now = KeQueryInterruptTime();
            if (now >= next_ring && cmd_q && cmd_q->qhdr_read_idx != cmd_q->qhdr_write_idx) {
                Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
                next_ring = now + 1000000ULL;
            }
            SleepUs(200u);
        }
    }

    if (cmd_q) { reply->CmdWriteIdx = cmd_q->qhdr_write_idx; reply->CmdReadIdx = cmd_q->qhdr_read_idx; }
    if (msg_q) { reply->MsgWriteIdx = msg_q->qhdr_write_idx; reply->MsgReadIdx = msg_q->qhdr_read_idx; }
    CaptureCoreDebugLog(core);

    MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
    if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
    reply->Step = 3u;
    reply->NtStatus = status;
    return status;
}

NTSTATUS DadaIspCreateHandle(_In_ const DADA_ISP_HANDLE_REQ *req, _Out_ DADA_ISP_HANDLE_REPLY *reply) {
    /* Copy req before zeroing reply because METHOD_BUFFERED aliases input & output buffers */
    const DADA_ISP_HANDLE_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    if (in_req.CoreIndex > 1u) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    reply->CoreIndex = in_req.CoreIndex;

    ISP_CORE_RUNTIME *core = &gCores[in_req.CoreIndex];
    if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockAcquire(gHfiLocks[in_req.CoreIndex], NULL);
    if (core->HwWedged) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_DEVICE_HARDWARE_ERROR;
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    if (!core->Booted || !core->SharedVa) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    const ULONG cmd_type = (in_req.CoreIndex == 0u) ? DADA_HFI_CMD_IPEBPS_CREATE_HANDLE : DADA_HFI_CMD_OFE_CREATE_HANDLE;
    const ULONG ack_type = (in_req.CoreIndex == 0u) ? DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK : DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK;
    const ULONG default_htype = (in_req.CoreIndex == 0u) ? DADA_HFI_HANDLE_TYPE_RT : DADA_HFI_OFE_HANDLE_TYPE_RT;
    const ULONG htype = in_req.HandleType ? in_req.HandleType : default_htype;

    reply->Step = 1u;
    DADA_HFI_PKT_CREATE_HANDLE cmd;
    DadaHfiBuildCreateHandle(&cmd, cmd_type, htype, in_req.UserArg1, in_req.UserArg2);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &cmd, sizeof(cmd)) != 0) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
        reply->NtStatus = STATUS_IO_DEVICE_ERROR;
        return STATUS_IO_DEVICE_ERROR;
    }
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

    reply->Step = 2u;
    ULONG timeout_ms = (in_req.TimeoutMs >= 50u && in_req.TimeoutMs <= 5000u) ? in_req.TimeoutMs : 1500u;
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_ms * 10000ULL;
    ULONGLONG next_ring = KeQueryInterruptTime() + 1000000ULL;
    NTSTATUS status = STATUS_IO_TIMEOUT;
    UCHAR msg_buf[256];
    DADA_HFI_Q_HDR *cmd_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_CMD_INDEX);
    DADA_HFI_Q_HDR *msg_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_MSG_INDEX);

    while (KeQueryInterruptTime() < deadline) {
        ULONG ob_irq = Rd32(csr, ICP_CSR_OB_IRQ_STATUS);
        if (ob_irq) {
            Wr32(csr, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
            Wr32(csr, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
        }
        uint32_t got = 0;
        int rc = DadaHfiQueueRead(core->SharedVa, DADA_HFI_Q_MSG_INDEX, msg_buf, sizeof(msg_buf), &got);
        if (rc == 0 && got >= 8u) {
            ULONG ptype = *(const ULONG *)(msg_buf + 4u);
            if (ptype == ack_type && got >= sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) {
                const DADA_HFI_PKT_CREATE_HANDLE_ACK *ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
                reply->ReplyPacketType = ack->packet_type;
                reply->ErrorType = ack->error_type;
                reply->Handle = ack->handle;
                reply->EchoUserArg1 = ack->user_arg1;
                reply->EchoUserArg2 = ack->user_arg2;
                status = (ack->error_type == 0u && ack->handle != 0u) ? STATUS_SUCCESS : STATUS_DEVICE_HARDWARE_ERROR;
                break;
            } else if (reply->ReplyPacketType == 0u) {
                reply->ReplyPacketType = ptype;
            }
        } else {
            ULONGLONG now = KeQueryInterruptTime();
            if (now >= next_ring && cmd_q && cmd_q->qhdr_read_idx != cmd_q->qhdr_write_idx) {
                Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
                next_ring = now + 1000000ULL;
            }
            SleepUs(200u);
        }
    }

    if (cmd_q) { reply->CmdWriteIdx = cmd_q->qhdr_write_idx; reply->CmdReadIdx = cmd_q->qhdr_read_idx; }
    if (msg_q) { reply->MsgWriteIdx = msg_q->qhdr_write_idx; reply->MsgReadIdx = msg_q->qhdr_read_idx; }
    CaptureCoreDebugLog(core);

    MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
    if (gHfiLocks[in_req.CoreIndex] != NULL) WdfWaitLockRelease(gHfiLocks[in_req.CoreIndex]);
    reply->Step = 3u;
    reply->NtStatus = status;
    return status;
}

/* Diagnostic OFE ioctl only. The firmware reuses the first CDM pages
 * for its post-timeout dump. Sample the command bytes before that happens.
 * This is an observation of a live producer, not an atomic register dump. */
#define OFE_CDM_SAMPLE_BYTES 0x20000u
_Static_assert(OFE_CDM_SAMPLE_BYTES <= DADA_ISP_CDM_BUF_BYTES, "CDM sample exceeds buffer");
typedef struct _OFE_CDM_SAMPLE {
    PUCHAR Source;
    PUCHAR Copy;
    BOOLEAN Taken;
} OFE_CDM_SAMPLE;

static VOID FinishOfeSample(OFE_CDM_SAMPLE *sample) {
    if (!sample->Copy) return;
    if (sample->Taken) {
        (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_cdm_early.bin",
                              sample->Copy, OFE_CDM_SAMPLE_BYTES);
    }
    ExFreePool(sample->Copy);
    sample->Copy = NULL;
}

static VOID HfiWaitTimerCallback(_In_ PEX_TIMER Timer, _In_opt_ PVOID Context) {
    UNREFERENCED_PARAMETER(Timer);
    if (Context) {
        KeSetEvent((PKEVENT)Context, IO_NO_INCREMENT, FALSE);
    }
}

static VOID HfiWaitSleepUs(ISP_CORE_RUNTIME *core, ULONG us) {
    if (core) {
        if (!core->HfiWaitEventInit) {
            KeInitializeEvent(&core->HfiWaitEvent, SynchronizationEvent, FALSE);
            core->HfiWaitEventInit = TRUE;
        }
        if (!core->HfiWaitTimer) {
            core->HfiWaitTimer = ExAllocateTimer(HfiWaitTimerCallback, &core->HfiWaitEvent, EX_TIMER_HIGH_RESOLUTION);
        }
        if (core->HfiWaitTimer) {
            EXT_SET_PARAMETERS params;
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            KeClearEvent(&core->HfiWaitEvent);
            (VOID)ExSetTimer(core->HfiWaitTimer, -((LONGLONG)us * 10LL), 0LL, &params);
            KeWaitForSingleObject(&core->HfiWaitEvent, Executive, KernelMode, FALSE, NULL);
            return;
        }
    }
    SleepUs(us);
}

static NTSTATUS HfiWaitForPacketEx(ISP_CORE_RUNTIME *core, PUCHAR csr, ULONG expected_ptype,
                                 ULONG timeout_ms, UCHAR *out_buf, ULONG out_cap,
                                 ULONG *out_got, ULONG *out_first_other, OFE_CDM_SAMPLE *sample) {
    const ULONGLONG start_tick = KeQueryInterruptTime();
    const ULONGLONG deadline = start_tick + (ULONGLONG)timeout_ms * 10000ULL;
    const BOOLEAN is_frame_wait = (expected_ptype == DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK ||
                                   expected_ptype == DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK);
    /* Zero-lag / low-CPU wait for Titan 980 hardware ISP frames:
     * 1) Immediate fast poll for up to 2.0 ms (10us step) -> catches already-completed pipelined
     *    OFE frames in 0us and short frames with 0ms scheduler wakeup lag.
     * 2) High-res 250us timer sleeps (0% CPU, <0.25ms jitter) while HW crunches 4K/8K/50MP. */
    const ULONGLONG fast_spin_until = start_tick + (is_frame_wait ? 20000ULL : 5000ULL);
    ULONGLONG next_ring = start_tick + 1000000ULL;
    DADA_HFI_Q_HDR *cmd_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_CMD_INDEX);
    if (out_got) *out_got = 0u;
    if (out_first_other) *out_first_other = 0u;

    while (KeQueryInterruptTime() < deadline) {
        if (sample && sample->Copy && !sample->Taken &&
            KeQueryInterruptTime() - start_tick >= 200000ULL) { /* 20 ms */
            KeMemoryBarrier();
            RtlCopyMemory(sample->Copy, sample->Source, OFE_CDM_SAMPLE_BYTES);
            sample->Taken = TRUE;
        }
        ULONG ob_irq = Rd32(csr, ICP_CSR_OB_IRQ_STATUS);
        if (ob_irq) {
            Wr32(csr, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
            Wr32(csr, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
            if (ob_irq & 0x10u) {
                /* WDT_BITE_WS0 fired: wedge core immediately so callers skip PAS_SHUTDOWN/bus teardown */
                core->HwWedged = TRUE;
                if (out_first_other) *out_first_other = 0xDEAD0010u;
                return STATUS_DEVICE_HARDWARE_ERROR;
            }
        }
        uint32_t got = 0;
        int rc = DadaHfiQueueRead(core->SharedVa, DADA_HFI_Q_MSG_INDEX, out_buf, out_cap, &got);
        if (rc == 0 && got >= 8u) {
            ULONG ptype = *(const ULONG *)(out_buf + 4u);
            if (ptype == expected_ptype) {
                if (out_got) *out_got = got;
                return STATUS_SUCCESS;
            }
            if (out_first_other && *out_first_other == 0u) *out_first_other = ptype;
            if (ptype == DADA_HFI_MSG_SYS_EVENT_NOTIFY) {
                if (out_got) *out_got = got;
                return STATUS_DEVICE_HARDWARE_ERROR;
            }
        } else {
            ULONGLONG now = KeQueryInterruptTime();
            if (now >= next_ring && cmd_q && cmd_q->qhdr_read_idx != cmd_q->qhdr_write_idx) {
                Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
                next_ring = now + 1000000ULL;
            }
            if (now < fast_spin_until) {
                KeStallExecutionProcessor(10u);
            } else {
                HfiWaitSleepUs(core, 250u);
            }
        }
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS HfiWaitForPacket(ISP_CORE_RUNTIME *core, PUCHAR csr, ULONG expected_ptype,
                                 ULONG timeout_ms, UCHAR *out_buf, ULONG out_cap,
                                 ULONG *out_got, ULONG *out_first_other) {
    return HfiWaitForPacketEx(core, csr, expected_ptype, timeout_ms, out_buf, out_cap,
                              out_got, out_first_other, NULL);
}

static NTSTATUS EnsureCoreHfiReady(ISP_CORE_RUNTIME *core, PUCHAR csr, ULONG timeout_ms, ULONG *out_init_err) {
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    if (out_init_err) *out_init_err = 0u;

    if (!core->SysInitDone) {
        DADA_HFI_PKT_SYS_INIT init_cmd;
        DadaHfiBuildSysInit(&init_cmd);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &init_cmd, sizeof(init_cmd)) != 0) {
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        NTSTATUS st = HfiWaitForPacket(core, csr, DADA_HFI_MSG_SYS_INIT_DONE, timeout_ms,
                                       msg_buf, sizeof(msg_buf), &got, &other);
        if (!NT_SUCCESS(st)) return st;
        if (got >= 12u) {
            ULONG err = *(const ULONG *)(msg_buf + 8u);
            if (out_init_err) *out_init_err = err;
            if (err != 0u) return STATUS_DEVICE_HARDWARE_ERROR;
        }
        core->SysInitDone = TRUE;
    }

    /* Run 19: DEBUG_CFG first (so MEM_REGIONS / CORE_PC / UBWC handling is logged at full level),
     * then SM8750 HFI_PROPERTY_SYSTEM_MEM_REGIONS (real HW PAs so FW never touches 0x8010xxxx Gunyah XPU),
     * core PC disable (0x00010000 for ICP0 IPE0, 0x00000001 for ICP1 OFE) and UBWC_CONFIG_EX.
     * SET_PROPERTY has no ACK: every enqueue is checked and a SYS_PING FIFO barrier confirms the firmware
     * consumed the whole batch without a SYS_EVENT_NOTIFY before UbwcCfgDone is latched. */
    if (!core->UbwcCfgDone) {
        DADA_HFI_PKT_SET_DEBUG_CFG dbg_cmd;
        DadaHfiBuildSetDebugCfg(&dbg_cmd, DADA_HFI_DEBUG_LVL_ALL, DADA_HFI_DEBUG_MODE_QUEUE);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &dbg_cmd, sizeof(dbg_cmd)) != 0) {
            DbgPrint("dada_isp: core%u HFI enqueue failed prop=0x%08x\n", core->CoreIndex, DADA_HFI_PROP_SYS_DEBUG_CFG);
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        SleepMs(2u);

        DADA_HFI_PKT_SET_MEM_REGIONS mem_cmd;
        DadaHfiBuildSetMemRegions(&mem_cmd);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &mem_cmd, sizeof(mem_cmd)) != 0) {
            DbgPrint("dada_isp: core%u HFI enqueue failed prop=0x%08x\n", core->CoreIndex, DADA_HFI_PROP_SYS_MEM_REGIONS);
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        SleepMs(2u);

        DADA_HFI_PKT_SET_DEBUG_CFG pc_cmd;
        const ULONG pc_prop = (core->CoreIndex == 0u) ? DADA_HFI_PROP_SYS_IPE_BPS_PC : DADA_HFI_PROP_SYS_OFE_PC;
        DadaHfiBuildSetCorePc(&pc_cmd, pc_prop, 0u, (core->CoreIndex == 0u) ? 0x00010000u : 0x00000001u);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &pc_cmd, sizeof(pc_cmd)) != 0) {
            DbgPrint("dada_isp: core%u HFI enqueue failed prop=0x%08x\n", core->CoreIndex, pc_prop);
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        SleepMs(2u);

        DADA_HFI_PKT_SET_UBWC_CFG_EX ubwc_cmd;
        DadaHfiBuildSetUbwcCfgEx(&ubwc_cmd,
                                 0u, 0u,
                                 DADA_SM8750_UBWC_FETCH_CFG, DADA_SM8750_UBWC_WRITE_CFG,
                                 DADA_SM8750_UBWC_FETCH_CFG, DADA_SM8750_UBWC_WRITE_CFG);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &ubwc_cmd, sizeof(ubwc_cmd)) != 0) {
            DbgPrint("dada_isp: core%u HFI enqueue failed prop=0x%08x\n", core->CoreIndex, DADA_HFI_PROP_SYS_UBWC_CONFIG_EX);
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

        /* FIFO barrier: PING_ACK implies every preceding SET_PROPERTY packet was executed */
        DADA_HFI_PKT_SYS_PING barrier;
        const ULONGLONG barrier_tag = DADA_HFI_PROP_BARRIER_TAG | (ULONGLONG)core->CoreIndex;
        DadaHfiBuildSysPing(&barrier, barrier_tag);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &barrier, sizeof(barrier)) != 0) {
            DbgPrint("dada_isp: core%u HFI property barrier enqueue failed\n", core->CoreIndex);
            return STATUS_IO_DEVICE_ERROR;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        got = 0u;
        other = 0u;
        NTSTATUS bst = HfiWaitForPacket(core, csr, DADA_HFI_MSG_SYS_PING_ACK, timeout_ms,
                                        msg_buf, sizeof(msg_buf), &got, &other);
        CaptureCoreDebugLog(core);
        if (!NT_SUCCESS(bst)) {
            DbgPrint("dada_isp: core%u HFI property barrier st=0x%08x first_other=0x%08x\n",
                     core->CoreIndex, (ULONG)bst, other);
            return bst;
        }
        if (got < sizeof(DADA_HFI_PKT_SYS_PING_ACK) ||
            ((const DADA_HFI_PKT_SYS_PING_ACK *)msg_buf)->client_data != barrier_tag) {
            DbgPrint("dada_isp: core%u HFI property barrier echo mismatch\n", core->CoreIndex);
            return STATUS_DATA_ERROR;
        }
        core->UbwcCfgDone = TRUE;
    }
    return STATUS_SUCCESS;
}

static ULONG OfeOpModeForHandleType(ULONG htype) {
    if (htype == DADA_HFI_OFE_HANDLE_TYPE_RT) return DADA_OFE_OPMODE_RT;
    if (htype == DADA_HFI_OFE_HANDLE_TYPE_SRT) return DADA_OFE_OPMODE_SRT;
    return DADA_OFE_OPMODE_NRT;
}

/* Pre-HW firmware parameter/config rejections never touch HW/CDM and leave the ICP
 * core healthy: CAMERAICP_EBADPARM (HFI err=4 / 0x000A0001), CAMERAICP_ENOMEMORY
 * (HFI err=5 / 0x000A0002), and CAMERAICP_EUNSUPPORTED (HFI err=6 / 0x000A0003).
 * Only real HW/CDM/timeout faults wedge the engine. */
#define DADA_HFI_ERR_BADPARM          4u
#define DADA_HFI_ERR_ENOMEMORY        5u
#define DADA_HFI_ERR_EUNSUPPORTED     6u

static BOOLEAN HfiFrameErrWedgesHw(ULONG error_type, ULONG frame_result) {
    if (error_type == 0u && frame_result == 0u) return FALSE;
    if (error_type == DADA_HFI_ERR_BADPARM ||
        error_type == DADA_HFI_ERR_ENOMEMORY ||
        error_type == DADA_HFI_ERR_EUNSUPPORTED) {
        return FALSE;
    }
    if (frame_result == 0x000A0001u || frame_result == 0x000A0002u || frame_result == 0x000A0003u) {
        return FALSE;
    }
    return TRUE;
}

static BOOLEAN AcquireDiagnosticBusyLock(VOID) {
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (gStream.Active || InterlockedCompareExchange(&gIspBusy, 1, 0) != 0) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        return FALSE;
    }
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    return TRUE;
}

NTSTATUS DadaIspOfeConfig(_In_ const DADA_ISP_OFE_CONFIG_REQ *req, _Out_ DADA_ISP_OFE_CONFIG_REPLY *reply) {
    /* Copy req before zeroing reply because METHOD_BUFFERED aliases input & output buffers */
    const DADA_ISP_OFE_CONFIG_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (!AcquireDiagnosticBusyLock()) {
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    ISP_CORE_RUNTIME *core = &gCores[1]; /* ICP1 / OFE (Domain 4) */
    if (!core->Booted || !core->SharedVa || core->HwWedged) {
        InterlockedExchange(&gIspBusy, 0);
        NTSTATUS err_st = core->HwWedged ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_DEVICE_NOT_READY;
        reply->NtStatus = err_st;
        return err_st;
    }

    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    const ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 5000u) ? in_req.TimeoutMs : 1500u;
    const ULONG width = in_req.Width ? in_req.Width : 2560u;
    const ULONG height = in_req.Height ? in_req.Height : 1920u;
    const ULONG in_fmt = in_req.InFormat ? in_req.InFormat : DADA_OFE_FMT_MIPI_10;
    const ULONG out_fmt = in_req.OutFormat ? in_req.OutFormat : DADA_OFE_FMT_LINEAR_NV12;
    const ULONG out_port = (in_req.OutPort < DADA_OFE_MAX_OUT_PORTS) ? in_req.OutPort : DADA_OFE_OUT_PORT_VIDEO_FULL;
    const ULONG htype = (in_req.HandleType >= DADA_HFI_OFE_HANDLE_TYPE_RT &&
                         in_req.HandleType <= DADA_HFI_OFE_HANDLE_TYPE_SRT)
                            ? in_req.HandleType : DADA_HFI_OFE_HANDLE_TYPE_NRT;

    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS status = STATUS_SUCCESS;

    if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);

    /* Step 1: Ensure HFI_CMD_SYS_INIT + UBWC_CONFIG_EX completed on ICP1 */
    reply->Step = 1u;
    status = EnsureCoreHfiReady(core, csr, timeout_ms, &reply->InitDoneError);
    if (!NT_SUCCESS(status)) {
        if (status == STATUS_IO_TIMEOUT) core->HwWedged = TRUE;
        goto done;
    }

    /* Step 2: Create OFE session handle (or reuse ActiveOfeHandle if already open) */
    reply->Step = 2u;
    ULONG fw_handle = core->ActiveOfeHandle;
    if (fw_handle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_OFE_CREATE_HANDLE, htype,
                                 0x444144414F464531ULL, 1ULL);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            status = STATUS_IO_DEVICE_ERROR;
            goto done;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        status = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
        if (!NT_SUCCESS(status) || got < sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) {
            if (status == STATUS_IO_TIMEOUT || core->HwWedged) core->HwWedged = TRUE;
            if (NT_SUCCESS(status)) status = STATUS_DATA_ERROR;
            goto done;
        }
        const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
        reply->HandleErrType = ch_ack->error_type;
        reply->Handle = ch_ack->handle;
        if (ch_ack->error_type != 0u || ch_ack->handle == 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto done;
        }
        fw_handle = ch_ack->handle;
        core->ActiveOfeHandle = fw_handle;
        core->ActiveOfeHandleType = htype;
    } else {
        reply->Handle = fw_handle;
    }

    /* Step 3: Build DADA_OFE_CONFIG_IO (0xA1F0 B) inside SHARED_MEM and send CONFIG_IO indirect command */
    reply->Step = 3u;
    if (sizeof(DADA_OFE_CONFIG_IO) > DADA_HFI_SHARED_MEM_BYTES) {
        status = STATUS_BUFFER_OVERFLOW;
        goto done;
    }
    DADA_OFE_CONFIG_IO *cfg_va = (DADA_OFE_CONFIG_IO *)(core->SharedVa + DADA_HFI_SHARED_MEM_OFFSET);
    const ULONG cfg_iova = core->HfiLayout.shared_mem_iova;
    reply->ConfigIova = cfg_iova;
    if (DadaHfiBuildOfeConfigIo(cfg_va, width, height,
                                DADA_OFE_IN_PORT_FE0, in_fmt, 0u,
                                out_port, out_fmt, 0x4F46454346473031ULL) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto done;
    }
    KeMemoryBarrier();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg_cmd;
    DadaHfiBuildDevAsyncIndirect(&cfg_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_CONFIG_IO, fw_handle, cfg_iova,
                                 0x4441444143464731ULL, 1ULL);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg_cmd, sizeof(cfg_cmd)) != 0) {
        status = STATUS_IO_DEVICE_ERROR;
        goto done;
    }
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

    status = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms,
                              msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(status)) {
        reply->ConfigAckType = other;
        if (status == STATUS_IO_TIMEOUT || core->HwWedged) {
            core->HwWedged = TRUE;
            goto done;
        }
        goto maybe_destroy;
    }
    if (got >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *ack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        reply->ConfigAckType = ack->packet_type;
        reply->ConfigErrType = ack->error_type;
        if (got >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) + 4u) {
            reply->ConfigRc = *(const ULONG *)(msg_buf + sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR));
        }
        if (ack->error_type != 0u || reply->ConfigRc != 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else {
        status = STATUS_DATA_ERROR;
    }

maybe_destroy:
    /* Step 4: Destroy OFE handle unless Flags bit 0 requests keeping it open */
    if (!(in_req.Flags & 1u) && core->ActiveOfeHandle != 0u) {
        reply->Step = 4u;
        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                    DADA_HFI_OFE_OPCODE_DESTROY, core->ActiveOfeHandle,
                                    0x4441444144535431ULL, 2ULL, 0x44535431ULL);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
            Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
            ULONG dgot = 0u, dother = 0u;
            NTSTATUS dst_st = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, timeout_ms,
                                               msg_buf, sizeof(msg_buf), &dgot, &dother);
            if (NT_SUCCESS(dst_st) && dgot >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
                const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *dack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
                reply->DestroyAckType = dack->packet_type;
                reply->DestroyErrType = dack->error_type;
                if (dgot >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) + 4u) {
                    reply->DestroyStatus = *(const ULONG *)(msg_buf + sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR));
                }
            } else {
                reply->DestroyAckType = dother;
            }
        }
        core->ActiveOfeHandle = 0u;
    }

done:
    {
        DADA_HFI_Q_HDR *cmd_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_CMD_INDEX);
        DADA_HFI_Q_HDR *msg_q = DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_MSG_INDEX);
        if (cmd_q) { reply->CmdWriteIdx = cmd_q->qhdr_write_idx; reply->CmdReadIdx = cmd_q->qhdr_read_idx; }
        if (msg_q) { reply->MsgWriteIdx = msg_q->qhdr_write_idx; reply->MsgReadIdx = msg_q->qhdr_read_idx; }
    }
    CaptureCoreDebugLog(core);
    RtlCopyMemory(reply->DebugLog, core->State.SfrMessage, sizeof(reply->DebugLog));
    if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
    MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
    reply->NtStatus = status;
    InterlockedExchange(&gIspBusy, 0);
    return status;
}

static BOOLEAN SaveRawDebugRingToFile(const UCHAR *ring, ULONG dbg_bytes, const WCHAR *nt_path,
                                      UCHAR out_tail[512]) {
    if (out_tail) RtlZeroMemory(out_tail, 512u);
    if (!ring || dbg_bytes < 8u) return FALSE;
    if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;

    const ULONG cap = 65536u;
    UCHAR *txt = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, cap, 'gDdI');
    if (!txt) return FALSE;
    ULONG pos = 0u;

    ULONG scan_end = dbg_bytes;
    ULONG off = 0u;
    {
        ULONG first_sz = *(const ULONG *)(ring + 0u);
        ULONG first_ty = *(const ULONG *)(ring + 4u);
        if (first_ty != DADA_HFI_MSG_SYS_DEBUG || first_sz < 8u || (first_sz & 3u) != 0u || first_sz > DADA_HFI_DBG_Q_BYTES) {
            scan_end = DADA_HFI_DBG_Q_BYTES;
        }
    }
    while (off + 8u <= scan_end && pos + 4u < cap) {
        ULONG pkt_sz = *(const ULONG *)(ring + off);
        ULONG pkt_ty = *(const ULONG *)(ring + off + 4u);
        if (pkt_ty != DADA_HFI_MSG_SYS_DEBUG || pkt_sz < 24u || pkt_sz > 512u || (pkt_sz & 3u) != 0u || off + pkt_sz > scan_end) {
            off += 4u;
            continue;
        }
        ULONG start = off + 24u;
        for (ULONG i = start; i < off + pkt_sz && pos + 2u < cap; i++) {
            UCHAR ch = ring[i];
            if (ch == 0u) break;
            if (ch >= 0x20u && ch <= 0x7Eu) txt[pos++] = ch;
        }
        txt[pos++] = (UCHAR)'\n';
        off += pkt_sz;
    }

    if (out_tail && pos > 0u) {
        ULONG tail_start = (pos > 511u) ? (pos - 511u) : 0u;
        ULONG tail_len = pos - tail_start;
        for (ULONG i = 0u; i < tail_len; i++) {
            UCHAR c = txt[tail_start + i];
            out_tail[i] = (c == (UCHAR)'\n') ? (UCHAR)'|' : c;
        }
        out_tail[tail_len] = 0u;
    }

    BOOLEAN saved = (pos > 0u) && NT_SUCCESS(WriteKernelFile(nt_path, txt, pos));
    ExFreePool(txt);
    return saved;
}

static ULONG NormalizeCdmBufBytes(ULONG requested_bytes) {
    ULONG sz = (requested_bytes > DADA_ISP_CDM_BUF_BYTES) ? requested_bytes : DADA_ISP_CDM_BUF_BYTES;
    if (sz > DADA_ISP_CDM_BUF_MAX_BYTES) sz = DADA_ISP_CDM_BUF_MAX_BYTES;
    return (sz + 0xFFFu) & ~0xFFFu;
}

static ULONG NormalizeIpeScratchBytes(ULONG requested_bytes) {
    ULONG sz = (requested_bytes > DADA_IPE_SCRATCH_MIN_BYTES) ? requested_bytes : DADA_IPE_SCRATCH_MIN_BYTES;
    if (sz > DADA_IPE_SCRATCH_MAX_BYTES) sz = DADA_IPE_SCRATCH_MAX_BYTES;
    return (sz + 0xFFFu) & ~0xFFFu;
}

/* Only exact packed RAW10 files may enter a real single-frame or chained pass. */
static VOID FillSyntheticRaw10Pattern(UCHAR *dst, ULONG width, ULONG height) {
    /* Bright 10-bit MIPI RAW10 Bayer pattern (4 pixels -> 5 bytes):
     * horizontal ramp 128..960 across X with 3 distinct vertical color bands
     * (top=neutral gray, mid=warm R>G>B, bot=cool B>G>R) for unambiguous OFE verification. */
    const ULONG row_bytes = (width * 5u) / 4u;
    const ULONG h3 = height / 3u;
    for (ULONG y = 0u; y < height; y++) {
        UCHAR *row = dst + (SIZE_T)y * (SIZE_T)row_bytes;
        const ULONG band = (y < h3) ? 0u : ((y < 2u * h3) ? 1u : 2u);
        for (ULONG x = 0u; x + 3u < width; x += 4u) {
            ULONG p[4];
            for (ULONG k = 0u; k < 4u; k++) {
                const ULONG gx = x + k;
                ULONG v = 128u + ((gx * 832u) / (width > 1u ? (width - 1u) : 1u));
                const ULONG bayer_phase = ((y & 1u) << 1u) | (gx & 1u);
                if (band == 1u) {
                    if (bayer_phase == 0u) v = (v * 5u) / 4u;      /* boost R/Gr */
                    else if (bayer_phase == 3u) v = v / 2u;        /* cut B */
                } else if (band == 2u) {
                    if (bayer_phase == 3u) v = (v * 5u) / 4u;      /* boost B */
                    else if (bayer_phase == 0u) v = v / 2u;        /* cut R */
                }
                if (v > 1020u) v = 1020u;
                p[k] = v;
            }
            const ULONG o = (x / 4u) * 5u;
            row[o + 0u] = (UCHAR)(p[0] >> 2u);
            row[o + 1u] = (UCHAR)(p[1] >> 2u);
            row[o + 2u] = (UCHAR)(p[2] >> 2u);
            row[o + 3u] = (UCHAR)(p[3] >> 2u);
            row[o + 4u] = (UCHAR)((p[0] & 3u) | ((p[1] & 3u) << 2u) |
                                  ((p[2] & 3u) << 4u) | ((p[3] & 3u) << 6u));
        }
    }
}

static NTSTATUS LoadCapturedRaw10(UCHAR *dst, ULONG bytes) {
    PUCHAR buf = NULL;
    ULONG size = 0u;
    NTSTATUS st = ReadKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\capture_raw10.bin", &buf, &size, bytes);
    if (!NT_SUCCESS(st)) return st;
    if (size == bytes) RtlCopyMemory(dst, buf, bytes);
    else st = STATUS_END_OF_FILE;
    ExFreePoolWithTag(buf, 'fIsD');
    return st;
}

NTSTATUS DadaIspOfeFrame(_In_ const DADA_ISP_OFE_FRAME_REQ *req, _Out_ DADA_ISP_OFE_FRAME_REPLY *reply) {
    const DADA_ISP_OFE_FRAME_REQ in_req = *req;
    const BOOLEAN host_check = (in_req.Flags & DADA_ISP_OFE_FLAG_DRYRUN) != 0u;
    BOOLEAN submitted = FALSE;
    OFE_CDM_SAMPLE sample = {0};
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (!AcquireDiagnosticBusyLock()) {
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    ISP_CORE_RUNTIME *core = &gCores[1]; /* ICP1 / OFE (Domain 4) */
    if (!core->Booted || !core->SharedVa || core->HwWedged) {
        InterlockedExchange(&gIspBusy, 0);
        NTSTATUS err_st = core->HwWedged ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_DEVICE_NOT_READY;
        reply->NtStatus = err_st;
        return err_st;
    }

    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    BOOLEAN hfi1_locked = FALSE;

    const ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 5000u) ? in_req.TimeoutMs : 1500u;
    const ULONG width = in_req.Width ? in_req.Width : 2560u;
    const ULONG height = in_req.Height ? in_req.Height : 1920u;
    const ULONG out_port = (in_req.OutPort < DADA_OFE_MAX_OUT_PORTS) ? in_req.OutPort : DADA_OFE_OUT_PORT_VIDEO_FULL;
    if (width < 64u || height < 64u || width > 8192u || height > 8192u ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const ULONG nv12_stride = DadaHfiNv12DmaStride(width);
    const ULONGLONG raw_bytes64 = (((ULONGLONG)width * 5ULL) / 4ULL) * (ULONGLONG)height;
    const ULONGLONG y_bytes64 = (ULONGLONG)nv12_stride * (ULONGLONG)height;
    const ULONGLONG uv_bytes64 = (ULONGLONG)nv12_stride * (ULONGLONG)(height / 2u);
    const ULONGLONG nv12_bytes64 = y_bytes64 + uv_bytes64;
    if (nv12_stride == 0u || raw_bytes64 > 0x20000000ULL || nv12_bytes64 > 0x20000000ULL) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const ULONG raw_bytes = (ULONG)raw_bytes64;
    const ULONG y_bytes = (ULONG)y_bytes64;
    const ULONG uv_bytes = (ULONG)uv_bytes64;
    const ULONG nv12_bytes = (ULONG)nv12_bytes64;
    const ULONG raw_alloc = (raw_bytes + 0x10000u + 0xFFFu) & ~0xFFFu;
    const ULONG nv12_alloc = (nv12_bytes + 0x10000u + 0xFFFu) & ~0xFFFu;

    PUCHAR raw_va = NULL;
    PUCHAR nv12_va = NULL;
    PUCHAR cdm_va = NULL;
    ULONG cdm_alloc = DADA_ISP_CDM_BUF_BYTES;
    ULONG cfg_cdm_req = 0u;

    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS status = STATUS_SUCCESS;
    BOOLEAN smmu_flt_valid = FALSE;
    ISP_SMMU_CB_FAULT_REPLY cb63_flt, cb62_flt;
    RtlZeroMemory(&cb63_flt, sizeof(cb63_flt));
    RtlZeroMemory(&cb62_flt, sizeof(cb62_flt));
    ISP_CAMNOC_NRT_DIAG nrt_diag;
    RtlZeroMemory(&nrt_diag, sizeof(nrt_diag));

    core->LastNrtErrSeen = FALSE;
    core->LastNrtErrPtype = 0u;
    core->LastNrtErrVld = 0u;
    core->LastNrtErrLog0 = 0u;
    core->LastNrtErrLog1 = 0u;

    /* Step 1: Allocate <4 GiB contiguous DMA buffers: MmCached for RAW10/NV12 frames (matching CB0 WB-WA),
     * or MmNonCached when diagnostic flag 0x100 ("noncached") is set; MmNonCached for CDM command buffer. */
    reply->Step = 1u;
    const MEMORY_CACHING_TYPE frame_cache =
        (in_req.Flags & DADA_ISP_OFE_FLAG_DIAG_NONCACHED) ? MmNonCached : MmCached;
    raw_va = AllocateIcpDma(raw_alloc, frame_cache);
    nv12_va = AllocateIcpDma(nv12_alloc, frame_cache);
    cdm_va = AllocateIcpDma(DADA_ISP_CDM_BUF_BYTES, MmNonCached);
    if (!raw_va || !nv12_va || !cdm_va) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }
    const ULONGLONG raw_pa_base = (ULONGLONG)MmGetPhysicalAddress(raw_va).QuadPart;
    const ULONGLONG nv12_pa_base = (ULONGLONG)MmGetPhysicalAddress(nv12_va).QuadPart;
    ULONGLONG cdm_pa = (ULONGLONG)MmGetPhysicalAddress(cdm_va).QuadPart;
    const ULONG pa8_off = (in_req.Flags & DADA_ISP_OFE_FLAG_PA8_CROSS) ? 0x100u : 0u;
    const ULONGLONG raw_pa = raw_pa_base + pa8_off;
    const ULONGLONG nv12_pa = nv12_pa_base + pa8_off;
    reply->RawPhys = raw_pa;
    reply->Nv12Phys = nv12_pa;
    RtlZeroMemory(raw_va, raw_alloc);
    RtlZeroMemory(nv12_va, nv12_alloc);
    RtlZeroMemory(cdm_va, DADA_ISP_CDM_BUF_BYTES);
    UCHAR *raw_data = raw_va + pa8_off;
    UCHAR *nv12_data = nv12_va + pa8_off;
    /* Fill output NV12 payload with 0xAA sentinel before DMA submit to distinguish "WE wrote 0x00" vs "WE never touched nv12_pa" */
    RtlFillMemory(nv12_data, nv12_bytes, 0xAAu);
    ULONG sent_y_chg = 0u, sent_uv_chg = 0u;
    UCHAR sent_b0 = 0xAAu, sent_b1 = 0xAAu;

    ULONG y_rows = 0u, uv_rows = 0u;
    if (!host_check && !(in_req.Flags & DADA_ISP_OFE_FLAG_CFG_ONLY)) {
        if (in_req.Flags & DADA_ISP_OFE_FLAG_SYNTHETIC) {
            FillSyntheticRaw10Pattern(raw_data, width, height);
            reply->RawLoadedOk = 1u;
        } else {
            status = LoadCapturedRaw10(raw_data, raw_bytes);
            if (!NT_SUCCESS(status)) goto cleanup;
            reply->RawLoadedOk = 1u;
        }
    }
    StreamCacheCleanInvalidate(raw_va, raw_alloc);
    StreamCacheCleanInvalidate(nv12_va, nv12_alloc);
    KeMemoryBarrier();

    /* Step 2: Verify SMMU SIDs mapped via \Device\DadaSmmu + HFI_CMD_SYS_INIT + UBWC_CONFIG_EX + DBG_Q */
    reply->Step = 2u;
    status = EnsureSmmuCameraConfigured();
    if (!NT_SUCCESS(status)) goto cleanup;
    if (gHfiLocks[1] != NULL) {
        WdfWaitLockAcquire(gHfiLocks[1], NULL);
        hfi1_locked = TRUE;
    }
    status = EnsureCoreHfiReady(core, csr, timeout_ms, NULL);
    if (!NT_SUCCESS(status)) {
        if (status == STATUS_IO_TIMEOUT) {
            core->HwWedged = TRUE;
            goto emergency_shutdown;
        }
        goto cleanup;
    }

    /* Step 3: Create OFE_NON_RT handle */
    reply->Step = 3u;
    ULONG fw_handle = core->ActiveOfeHandle;
    if (fw_handle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_OFE_CREATE_HANDLE, DADA_HFI_OFE_HANDLE_TYPE_NRT,
                                 0x444144414F464532ULL, 1ULL);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            status = STATUS_IO_DEVICE_ERROR;
            goto cleanup;
        }
        Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
        status = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
        if (!NT_SUCCESS(status) || got < sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) {
            if (status == STATUS_IO_TIMEOUT || core->HwWedged) {
                core->HwWedged = TRUE;
                goto emergency_shutdown;
            }
            if (NT_SUCCESS(status)) status = STATUS_DATA_ERROR;
            goto cleanup;
        }
        const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
        reply->Handle = ch_ack->handle;
        if (ch_ack->error_type != 0u || ch_ack->handle == 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto cleanup;
        }
        fw_handle = ch_ack->handle;
        core->ActiveOfeHandle = fw_handle;
        core->ActiveOfeHandleType = DADA_HFI_OFE_HANDLE_TYPE_NRT;
    } else {
        reply->Handle = fw_handle;
    }

    /* Step 4: Send OFE_CONFIG_IO (FE0 MIPI_10 -> VIDEO_FULL LINEAR_NV12) */
    reply->Step = 4u;
    BOOLEAN fack_failed = FALSE;
    BOOLEAN keep_dma_pinned = FALSE;
    UCHAR *shmem_va = core->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
    const ULONG shmem_iova = core->HfiLayout.shared_mem_iova;
    DADA_OFE_CONFIG_IO *cfg_va = (DADA_OFE_CONFIG_IO *)(shmem_va + DADA_OFE_SHMEM_CONFIG_IO_OFF);
    if (DadaHfiBuildOfeConfigIo(cfg_va, width, height,
                                DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                out_port, DADA_OFE_FMT_LINEAR_NV12, 0x4F46454346473032ULL) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_handle;
    }
    KeMemoryBarrier();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg_cmd;
    DadaHfiBuildDevAsyncIndirect(&cfg_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_CONFIG_IO, fw_handle,
                                 shmem_iova + DADA_OFE_SHMEM_CONFIG_IO_OFF,
                                 0x4441444143464732ULL, 1ULL);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg_cmd, sizeof(cfg_cmd)) != 0) {
        status = STATUS_IO_DEVICE_ERROR;
        goto destroy_handle;
    }
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
    status = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(status) || got < sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        if (status == STATUS_IO_TIMEOUT || core->HwWedged) goto emergency_shutdown;
        if (NT_SUCCESS(status)) status = STATUS_DATA_ERROR;
        goto destroy_handle;
    }
    {
        uint32_t cfg_err = 0u, cfg_rc = 0u, cdm_req = 0u;
        if (DadaHfiParseOfeConfigIoAck(msg_buf, got, &cfg_err, &cfg_rc, &cdm_req) != 0) {
            status = STATUS_DATA_ERROR;
            goto destroy_handle;
        }
        cfg_cdm_req = cdm_req;
        reply->ConfigErrType = cfg_err;
        reply->ConfigRc = cfg_rc;
        DbgPrint("dada_isp: OFE_CONFIG_IO err=%u rc=0x%08x cdmReq=%u\n", cfg_err, cfg_rc, cfg_cdm_req);
        if (cfg_err != 0u || cfg_rc != 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto destroy_handle;
        }
    }

    /* Step 5: Stage slout + dedicated <4 GiB cdmBuffer + OFE_FRAME_PROCESS and submit
     * Flags bit1 (0x2): stop after CONFIG_IO + DBG_Q (no FRAME_PROCESS)
     * Flags bit2 (0x4): host-check the normal descriptor even when CFG_ONLY is set */
    if (!host_check && (in_req.Flags & DADA_ISP_OFE_FLAG_CFG_ONLY)) {
        goto destroy_handle;
    }
    if (cfg_cdm_req > cdm_alloc) {
        if (cfg_cdm_req > DADA_ISP_CDM_BUF_MAX_BYTES) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto destroy_handle;
        }
        const ULONG bigger_cdm = NormalizeCdmBufBytes(cfg_cdm_req);
        PUCHAR new_cdm_va = AllocateIcpDma(bigger_cdm, MmNonCached);
        if (!new_cdm_va) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto destroy_handle;
        }
        RtlZeroMemory(new_cdm_va, bigger_cdm);
        MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
        cdm_va = new_cdm_va;
        cdm_pa = (ULONGLONG)MmGetPhysicalAddress(cdm_va).QuadPart;
        cdm_alloc = bigger_cdm;
    }
    reply->Step = 5u;
    UCHAR *slout_va = shmem_va + DADA_OFE_SHMEM_SLOUT_OFF;
    const ULONG slout_iova = shmem_iova + DADA_OFE_SHMEM_SLOUT_OFF;
    UCHAR *ofe_iq_va = shmem_va + DADA_OFE_SHMEM_IQ_OFF;
    const ULONG ofe_iq_iova = shmem_iova + DADA_OFE_SHMEM_IQ_OFF;
    const BOOLEAN use_host_cdm = ((in_req.Flags & DADA_ISP_OFE_FLAG_DIAG_NOIQ) == 0u);
    uint32_t cdm_arr_bytes = 0u, cdm_tot_bytes = 0u;
    if (DadaHfiBuildOfeSlout(slout_va, DADA_OFE_SHMEM_SLOUT_BYTES, width, height, out_port, in_req.Flags) != 0 ||
        DadaHfiBuildOfeIqSettings(ofe_iq_va, DADA_OFE_SHMEM_AUX_BYTES,
                                  DADA_OFE_FMT_MIPI_10, out_port, DADA_OFE_FMT_LINEAR_NV12) != 0 ||
        (use_host_cdm &&
         DadaHfiBuildOfeHostCdmDiag(ofe_iq_va + DADA_OFE_HOST_CDM_IN_IQ_OFF, DADA_OFE_HOST_CDM_TOTAL_BYTES,
                                    ofe_iq_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                                    out_port, DADA_OFE_FMT_LINEAR_NV12, in_req.Flags,
                                    &cdm_arr_bytes, &cdm_tot_bytes) != 0)) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_handle;
    }
    DadaHfiApplyOfeIqDiag(ofe_iq_va, in_req.Flags);

    DADA_OFE_FRAME_PROCESS *fp_va = (DADA_OFE_FRAME_PROCESS *)(shmem_va + DADA_OFE_SHMEM_FRAME_PROC_OFF);
    if (DadaHfiBuildOfeFrameProcess(fp_va, 1u,
                                    DADA_OFE_IN_PORT_FE0, (ULONG)raw_pa,
                                    out_port, (ULONG)nv12_pa, (ULONG)(nv12_pa + y_bytes),
                                    slout_iova, DADA_OFE_SHMEM_SLOUT_BYTES,
                                    (ULONG)cdm_pa, cdm_alloc) != 0 ||
        (!(in_req.Flags & DADA_ISP_OFE_FLAG_DIAG_NOIQ) &&
         DadaHfiSetOfeIqSettings(fp_va, ofe_iq_iova, DADA_OFE_IQ_SETTINGS_BYTES) != 0) ||
        (use_host_cdm &&
         DadaHfiSetOfeHostCdm(fp_va, ofe_iq_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                              cdm_arr_bytes, cdm_tot_bytes) != 0)) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_handle;
    }
    if (in_req.Flags & DADA_ISP_OFE_FLAG_DIAG_RAWPA) {
        /* Diagnostic rawpa bisect: pass unshifted 32-bit PA in buf_ptr[] */
        fp_va->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = (ULONG)raw_pa;
        fp_va->passes[0].out_bufs[0][out_port].buf_ptr[0] = (ULONG)nv12_pa;
        fp_va->passes[0].out_bufs[0][out_port].buf_ptr[1] = (ULONG)(nv12_pa + y_bytes);
    }
    fp_va->frame_op_mode = OfeOpModeForHandleType(core->ActiveOfeHandleType);
    fp_va->passes[0].pass_hdr[2] = 0u; /* byte offset into slout (OFEFC computes passData = slout + pass_hdr[2]) */
    /* Run 19 skipped the only pass and received EBADPARM in the collator.
     * Validate the actual pass locally, including diagnostic requests. */
    if ((host_check || (in_req.Flags & DADA_ISP_OFE_FLAG_DIAG_SKIP_VALIDATE) == 0u) &&
        DadaHfiValidateOfeFrame(cfg_va, slout_va, DADA_OFE_SHMEM_SLOUT_BYTES, fp_va,
                                DADA_OFE_IN_PORT_FE0, out_port,
                                (in_req.Flags & DADA_ISP_OFE_FLAG_PA8_CROSS) ? 0u : 1u) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_handle;
    }
    if (host_check) goto destroy_handle;
    StreamCacheCleanInvalidate(raw_va, raw_alloc);
    StreamCacheCleanInvalidate(nv12_va, nv12_alloc);
    KeMemoryBarrier();

    /* Abort cleanly before real OFE HW/CDM DMA if SF QTB ATOS preflight failed */
    if (gIcpBus.SfTbuStatus != STATUS_NOT_SUPPORTED && !NT_SUCCESS(gIcpBus.SfTbuStatus)) {
        DbgPrint("dada_isp: OFE aborting before DMA: SF QTB ATOS failed 0x%08x\n", (ULONG)gIcpBus.SfTbuStatus);
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto destroy_handle;
    }

    /* Clear stale CAMNOC_NRT error (only writes ERR_CLR if vld & 1) before HOST2ICPINT; ZERO SMMU writes while ICP is live */
    CamnocNrtClearStaleErr();

    sample.Source = cdm_va;
    sample.Copy = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, OFE_CDM_SAMPLE_BYTES, 'mCdI');
    DADA_HFI_PKT_DEV_ASYNC_INDIRECT fp_cmd;
    DadaHfiBuildDevAsyncIndirect(&fp_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_FRAME_PROCESS, fw_handle,
                                 shmem_iova + DADA_OFE_SHMEM_FRAME_PROC_OFF,
                                 0x4441444146503031ULL, 1ULL);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &fp_cmd, sizeof(fp_cmd)) != 0) {
        status = STATUS_IO_DEVICE_ERROR;
        goto destroy_handle;
    }
    submitted = TRUE;
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

    status = HfiWaitForPacketEx(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other, &sample);
    if (!NT_SUCCESS(status)) {
        reply->FrameAckType = other;
        /* Abort in-flight OFE HW/CDM transaction before PAS_SHUTDOWN so CAMNOC_NRT/OFE_GDSC teardown cannot hang/reset SoC */
        goto emergency_shutdown;
    }
    if (got >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *fack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        reply->FrameAckType = fack->packet_type;
        reply->FrameErrType = fack->error_type;
        if (got >= sizeof(*fack) + 4u) reply->FrameResult = *(const ULONG *)(msg_buf + sizeof(*fack));
        if (fack->error_type != 0u || reply->FrameResult != 0u) {
            /* Keep HwWedged=FALSE until AFTER OFE_OPCODE_DESTROY runs below so handle/DMA state
             * is retired cleanly, then mark HwWedged=TRUE on real HW faults (e.g. EHWVIOLATION=11)
             * so PAS_SHUTDOWN and DMA buffer frees are skipped. Pure SW EBADPARM (4) never touches HW. */
            fack_failed = HfiFrameErrWedgesHw(fack->error_type, reply->FrameResult);
            status = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else {
        core->HwWedged = TRUE;
        status = STATUS_DATA_ERROR;
    }

    /* Step 6: Inspect NV12 output buffer in RAM (file writes happen in cleanup: outside gHfiLocks[1]) */
    reply->Step = 6u;
    StreamCacheCleanInvalidate(nv12_va, nv12_alloc);
    KeMemoryBarrier();
    {
        const DADA_PLANE_STATS y_stats = DadaHfiPlaneStats(nv12_data, y_bytes, nv12_stride);
        const DADA_PLANE_STATS uv_stats = DadaHfiPlaneStats(nv12_data + y_bytes, uv_bytes, nv12_stride);
        const ULONG nz_y = y_stats.nonzero, nz_uv = uv_stats.nonzero;
        sent_y_chg = y_stats.changed;
        sent_uv_chg = uv_stats.changed;
        y_rows = y_stats.rows;
        uv_rows = uv_stats.rows;
        sent_b0 = nv12_data[0];
        sent_b1 = (nv12_bytes > 1u) ? nv12_data[1] : 0u;
        reply->NonZeroY = nz_y;
        reply->NonZeroUV = nz_uv;
        DbgPrint("dada_isp: OFE sentinel nv12_pa=0x%llx yChg=%u/%u uvChg=%u/%u nzY=%u nzUV=%u b0=0x%02x b1=0x%02x\n",
                 nv12_pa, sent_y_chg, y_bytes, sent_uv_chg, uv_bytes, nz_y, nz_uv, sent_b0, sent_b1);
    }
    CamnocNrtReadDiag(&nrt_diag);
    if (nrt_diag.Valid) {
        DbgPrint("dada_isp: OFE CAMNOC_NRT ctl=0x%08x vld=0x%08x e0..5=%08x %08x %08x %08x %08x %08x\n",
                 nrt_diag.MainCtl, nrt_diag.ErrVld,
                 nrt_diag.ErrLog[0], nrt_diag.ErrLog[1], nrt_diag.ErrLog[2],
                 nrt_diag.ErrLog[3], nrt_diag.ErrLog[4], nrt_diag.ErrLog[5]);
    }
    if (NT_SUCCESS(SmmuQueryDualCbFaults(FALSE, &cb63_flt, &cb62_flt))) {
        smmu_flt_valid = TRUE;
        DbgPrint("dada_isp: OFE SMMU cb63(sc=0x%08x,fsr=0x%08x,far=0x%016llx,syn=0x%08x) cb62(sc=0x%08x,fsr=0x%08x,far=0x%016llx,syn=0x%08x) gf=0x%08x gfar=0x%016llx ovl=%u\n",
                 cb63_flt.Sctlr, cb63_flt.Fsr, cb63_flt.Far, cb63_flt.Fsynr0,
                 cb62_flt.Sctlr, cb62_flt.Fsr, cb62_flt.Far, cb62_flt.Fsynr0,
                 cb63_flt.Gfsr, cb63_flt.Gfar, cb63_flt.OverlappingSmrCount);
    }

destroy_handle:
    if (!core->HwWedged && core->ActiveOfeHandle != 0u) {
        /* Let CAMERA_ICP_1 finish post-frame FrameDone release before DESTROY (avoids basemodule.c:589 race). */
        SleepMs(10u);
        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                    DADA_HFI_OFE_OPCODE_DESTROY, core->ActiveOfeHandle,
                                    0x4441444144535433ULL, 3ULL, 0x44535433ULL);
        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
            Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
            ULONG dgot = 0u, dother = 0u;
            NTSTATUS dst_st = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, 1000u,
                                               msg_buf, sizeof(msg_buf), &dgot, &dother);
            if (NT_SUCCESS(dst_st) && dgot >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
                const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *dack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
                reply->DestroyAckType = dack->packet_type;
                reply->DestroyErrType = dack->error_type;
                if (dack->error_type != 0u) core->HwWedged = TRUE;
            } else {
                reply->DestroyAckType = dother;
                core->HwWedged = TRUE;
            }
        }
        core->ActiveOfeHandle = 0u;
    } else {
        core->ActiveOfeHandle = 0u;
    }
    if (fack_failed) {
        /* If CAMERA_ICP_1 cleanly aborted CDM (CAMERAICP_ETIMEDOUT=9) AND cleanly completed
         * OFE_OPCODE_DESTROY with zero CAMNOC_NRT/SMMU/WDT faults, pin this frame's DMA buffers
         * and disable PAS_SHUTDOWN/BusRelease (UnsafeToTeardown=TRUE) for SoC safety, while
         * leaving HwWedged=FALSE so subsequent diagnostic OFE frames can run in the same boot. */
        const BOOLEAN clean_fw_abort =
            (!core->HwWedged) &&
            (reply->FrameErrType == 9u) &&
            (reply->DestroyAckType == DADA_HFI_MSG_OFE_ASYNC_CMD_ACK) &&
            (reply->DestroyErrType == 0u) &&
            (!nrt_diag.Valid || (nrt_diag.ErrVld & 1u) == 0u) &&
            (!smmu_flt_valid || (cb63_flt.Fsr == 0u && cb62_flt.Fsr == 0u && cb63_flt.Gfsr == 0u));
        core->UnsafeToTeardown = TRUE;
        keep_dma_pinned = TRUE;
        if (!clean_fw_abort) {
            core->HwWedged = TRUE;
        }
    }
    goto cleanup;

emergency_shutdown:
    /* Snapshot debug log, SEC_HEAP (ofe_bl.bin) and CDM buffer FIRST.
     * NEVER call PAS_SHUTDOWN or DadaIspIcpBusRelease() after timeout/WDT_BITE or in-flight HW/CDM fault;
     * gating OFE_GDSC/CAMNOC_NRT while AXI/CDM transactions may still be active causes immediate SoC reset. */
    {
        core->HwWedged = TRUE;
        UCHAR *dbg_snap = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_HFI_DBG_Q_BYTES, 'sDdI');
        ULONG dbg_bytes = 0u;
        DADA_HFI_Q_HDR *dbg_q = core->SharedVa ? DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_DBG_INDEX) : NULL;
        if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
            dbg_bytes = dbg_q->qhdr_write_idx * 4u;
            if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
            reply->DbgBytesTotal = dbg_bytes;
        }
        if (dbg_snap && dbg_bytes > 0u) {
            RtlCopyMemory(dbg_snap, core->SharedVa + DADA_HFI_DBG_RING_OFFSET, DADA_HFI_DBG_Q_BYTES);
        }
        if (hfi1_locked) {
            WdfWaitLockRelease(gHfiLocks[1]);
            hfi1_locked = FALSE;
        }
        if (csr) {
            MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
            csr = NULL;
        }
        FinishOfeSample(&sample);
        PersistNrtDiagTrace(core->LastNrtErrSeen ? "OFE_NRT_ERR" : "OFE_EMERG_FP",
                            core->LastNrtErrSeen ? core->LastNrtErrPtype : (ULONG)status,
                            core->LastNrtErrSeen ? core->LastNrtErrVld : other);
        DbgPrint("dada_isp: OFE emergency_shutdown step=%u st=0x%08x ack=0x%08x dbg=%u (HwWedged=1, bus kept active)\n",
                 reply->Step, (ULONG)status, reply->FrameAckType, dbg_bytes);
        (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_cdm.bin", cdm_va, cdm_alloc);
        if (core->SharedVa) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_bl.bin",
                                  core->SharedVa + DADA_HFI_SEC_HEAP_OFFSET, 0x20000u);
        }
        if (dbg_snap) {
            if (dbg_bytes > 0u && SaveRawDebugRingToFile(dbg_snap, dbg_bytes,
                    L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_dbg.log", reply->DebugLog)) {
                reply->LogSavedOk = 1u;
            }
            ExFreePool(dbg_snap);
        }
        if (!nrt_diag.Valid) {
            CamnocNrtReadDiag(&nrt_diag);
        }
        if (!smmu_flt_valid && NT_SUCCESS(SmmuQueryDualCbFaults(FALSE, &cb63_flt, &cb62_flt))) {
            smmu_flt_valid = TRUE;
        }
        if (smmu_flt_valid) {
            PrependSmmuFaultTag(reply->DebugLog, &cb63_flt, &cb62_flt, 0u);
        }
        if (nrt_diag.Valid) {
            PrependNrtTag(reply->DebugLog, &nrt_diag);
        }
        if (reply->Step < 5u) {
            if (cdm_va)  MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
            if (nv12_va) { if (frame_cache == MmCached) StreamCacheCleanInvalidate(nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(nv12_va, nv12_alloc, frame_cache); }
            if (raw_va)  { if (frame_cache == MmCached) StreamCacheCleanInvalidate(raw_va, raw_alloc); MmFreeContiguousMemorySpecifyCache(raw_va, raw_alloc, frame_cache); }
        }
        reply->NtStatus = status;
        InterlockedExchange(&gIspBusy, 0);
        return status;
    }

cleanup:
    {
        UCHAR *dbg_snap = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_HFI_DBG_Q_BYTES, 'sDdI');
        UCHAR *bl_snap = (submitted && core->SharedVa)
                             ? (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 0x20000u, 'bDdI')
                             : NULL;
        ULONG dbg_bytes = 0u;
        DADA_HFI_Q_HDR *dbg_q = core->SharedVa ? DadaHfiGetQueueHeader(core->SharedVa, DADA_HFI_Q_DBG_INDEX) : NULL;
        if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
            dbg_bytes = dbg_q->qhdr_write_idx * 4u;
            if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
        }
        reply->DbgBytesTotal = dbg_bytes;
        if (dbg_snap && dbg_bytes > 0u && core->SharedVa) {
            RtlCopyMemory(dbg_snap, core->SharedVa + DADA_HFI_DBG_RING_OFFSET, DADA_HFI_DBG_Q_BYTES);
        } else if (dbg_bytes == 0u) {
            CaptureCoreDebugLog(core);
            RtlCopyMemory(reply->DebugLog, core->State.SfrMessage, sizeof(reply->DebugLog));
        }
        if (bl_snap && core->SharedVa) {
            RtlCopyMemory(bl_snap, core->SharedVa + DADA_HFI_SEC_HEAP_OFFSET, 0x20000u);
        }
        if (hfi1_locked) {
            WdfWaitLockRelease(gHfiLocks[1]);
            hfi1_locked = FALSE;
        }
        if (csr) {
            ULONG ob_irq = Rd32(csr, ICP_CSR_OB_IRQ_STATUS);
            if (ob_irq) {
                Wr32(csr, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
                Wr32(csr, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
            }
            MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
            csr = NULL;
        }
        FinishOfeSample(&sample);
        if (submitted || core->LastNrtErrSeen) {
            PersistNrtDiagTrace(core->LastNrtErrSeen ? "OFE_NRT_ERR" : "OFE_POST_FP",
                                core->LastNrtErrSeen ? core->LastNrtErrPtype : (ULONG)status,
                                core->LastNrtErrSeen ? core->LastNrtErrVld : other);
        }
        if (submitted && cdm_va) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_cdm.bin", cdm_va, cdm_alloc);
        }
        if (bl_snap) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_bl.bin", bl_snap, 0x20000u);
            ExFreePool(bl_snap);
        }
        if (dbg_snap) {
            if (dbg_bytes > 0u && SaveRawDebugRingToFile(dbg_snap, dbg_bytes,
                    L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_dbg.log", reply->DebugLog)) {
                reply->LogSavedOk = 1u;
            }
            ExFreePool(dbg_snap);
        }
        if (smmu_flt_valid) {
            PrependSmmuFaultTag(reply->DebugLog, &cb63_flt, &cb62_flt, 0u);
        }
        if (nrt_diag.Valid) {
            PrependNrtTag(reply->DebugLog, &nrt_diag);
        }
        if (reply->Step >= 6u) {
            UCHAR rows_tag[48] = {0};
            ULONG pos = 0u;
            AppendAsciiStr(rows_tag, sizeof(rows_tag), &pos, "ROWS[y=");
            AppendHex32(rows_tag, sizeof(rows_tag), &pos, y_rows);
            AppendAsciiStr(rows_tag, sizeof(rows_tag), &pos, ",uv=");
            AppendHex32(rows_tag, sizeof(rows_tag), &pos, uv_rows);
            AppendAsciiStr(rows_tag, sizeof(rows_tag), &pos, "] ");
            PrependTagBuf(reply->DebugLog, rows_tag, pos);
            PrependSentinelTag(reply->DebugLog, sent_y_chg, sent_uv_chg, sent_b0, sent_b1);
        }
        if (reply->Step >= 6u && NT_SUCCESS(status) && y_rows == height && uv_rows == height / 2u &&
            DadaHfiNv12Ready(reply->FrameAckType, reply->FrameErrType, reply->FrameResult,
                             sent_y_chg, sent_uv_chg)) {
            if (NT_SUCCESS(WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_out_nv12.bin", nv12_data, nv12_bytes))) {
                reply->Nv12SavedOk = 1u;
            }
        }
    }
    /* Never free <4 GiB DMA/CDM/HangDump buffers back to Windows if OFE/CDM hit a HW fault/timeout
     * after Step 5 submission: flipping PTE cacheability or handing pages back while OFE/CAMNOC/ICP1
     * may still have residual bus/cache state risks delayed DMA-after-free or SoC reset. */
    if (!((core->HwWedged || keep_dma_pinned) && reply->Step >= 5u)) {
        if (reply->Step >= 5u) {
            KeMemoryBarrier();
            SleepMs(5u);
        }
        if (cdm_va)  MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
        if (nv12_va) { if (frame_cache == MmCached) StreamCacheCleanInvalidate(nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(nv12_va, nv12_alloc, frame_cache); }
        if (raw_va)  { if (frame_cache == MmCached) StreamCacheCleanInvalidate(raw_va, raw_alloc); MmFreeContiguousMemorySpecifyCache(raw_va, raw_alloc, frame_cache); }
    }
    reply->NtStatus = status;
    InterlockedExchange(&gIspBusy, 0);
    return status;
}

/* Helper to run a single OFE frame when CSR/buffers are already prepared by DadaIspIpeFrame (OFE->IPE0 chaining) */
static NTSTATUS RunOfePassOnIcp1(PUCHAR csr1, ULONG timeout_ms, ULONG width, ULONG height,
                                 ULONG out_port, ULONGLONG raw_pa, ULONGLONG nv12_pa,
                                 PUCHAR *io_cdm_va, ULONGLONG *io_cdm_pa, ULONG *io_cdm_bytes,
                                 ULONG *out_handle, ULONG *out_cfg_rc, ULONG *out_fp_res) {
    ISP_CORE_RUNTIME *core1 = &gCores[1];
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    const ULONG y_bytes = DadaHfiNv12DmaStride(width) * height;
    if (out_cfg_rc) *out_cfg_rc = 0u;
    if (out_fp_res) *out_fp_res = 0u;
    if (!core1->Booted || !core1->SharedVa) return STATUS_DEVICE_NOT_READY;
    if (core1->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!NT_SUCCESS(EnsureSmmuCameraConfigured())) return STATUS_DEVICE_CONFIGURATION_ERROR;

    if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);

    NTSTATUS st = EnsureCoreHfiReady(core1, csr1, timeout_ms, NULL);
    if (!NT_SUCCESS(st)) {
        if (st == STATUS_IO_TIMEOUT) core1->HwWedged = TRUE;
        goto unlock1;
    }

    ULONG fw_handle = core1->ActiveOfeHandle;
    if (fw_handle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_OFE_CREATE_HANDLE, DADA_HFI_OFE_HANDLE_TYPE_NRT,
                                 0x444144414F464331ULL, 1ULL);
        if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            st = STATUS_IO_DEVICE_ERROR;
            goto unlock1;
        }
        Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
        st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
        if (!NT_SUCCESS(st) || got < sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) {
            if (st == STATUS_IO_TIMEOUT) core1->HwWedged = TRUE;
            if (NT_SUCCESS(st)) st = STATUS_DATA_ERROR;
            goto unlock1;
        }
        const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
        if (ch_ack->error_type != 0u || ch_ack->handle == 0u) {
            st = STATUS_DEVICE_HARDWARE_ERROR;
            goto unlock1;
        }
        fw_handle = ch_ack->handle;
        core1->ActiveOfeHandle = fw_handle;
        core1->ActiveOfeHandleType = DADA_HFI_OFE_HANDLE_TYPE_NRT;
    }
    if (out_handle) *out_handle = fw_handle;

    BOOLEAN fack_failed1 = FALSE;
    UCHAR *shmem1 = core1->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
    const ULONG shmem1_iova = core1->HfiLayout.shared_mem_iova;
    DADA_OFE_CONFIG_IO *cfg_va = (DADA_OFE_CONFIG_IO *)(shmem1 + DADA_OFE_SHMEM_CONFIG_IO_OFF);
    if (DadaHfiBuildOfeConfigIo(cfg_va, width, height,
                                DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                out_port, DADA_OFE_FMT_LINEAR_NV12, 0x4F464543484E3031ULL) != 0) {
        st = STATUS_INVALID_PARAMETER;
        goto destroy1;
    }
    KeMemoryBarrier();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg_cmd;
    DadaHfiBuildDevAsyncIndirect(&cfg_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_CONFIG_IO, fw_handle,
                                 shmem1_iova + DADA_OFE_SHMEM_CONFIG_IO_OFF,
                                 0x4441444143484E31ULL, 1ULL);
    if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg_cmd, sizeof(cfg_cmd)) != 0) {
        st = STATUS_IO_DEVICE_ERROR;
        goto destroy1;
    }
    Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
    st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(st) || got < sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        if (st == STATUS_IO_TIMEOUT || core1->HwWedged) {
            core1->HwWedged = TRUE;
            goto unlock1;
        }
        if (NT_SUCCESS(st)) st = STATUS_DATA_ERROR;
        goto destroy1;
    }
    {
        uint32_t cfg_err = 0u, rc = 0u, cfg_cdm_req = 0u;
        if (DadaHfiParseOfeConfigIoAck(msg_buf, got, &cfg_err, &rc, &cfg_cdm_req) != 0) {
            st = STATUS_DATA_ERROR;
            goto destroy1;
        }
        if (out_cfg_rc) *out_cfg_rc = rc;
        if (cfg_err != 0u || rc != 0u) {
            st = STATUS_DEVICE_HARDWARE_ERROR;
            goto destroy1;
        }
        if (cfg_cdm_req > *io_cdm_bytes) {
            if (cfg_cdm_req > DADA_ISP_CDM_BUF_MAX_BYTES) {
                st = STATUS_INSUFFICIENT_RESOURCES;
                goto destroy1;
            }
            const ULONG bigger_cdm = NormalizeCdmBufBytes(cfg_cdm_req);
            PUCHAR new_cdm_va = AllocateIcpDma(bigger_cdm, MmNonCached);
            if (!new_cdm_va) {
                st = STATUS_INSUFFICIENT_RESOURCES;
                goto destroy1;
            }
            RtlZeroMemory(new_cdm_va, bigger_cdm);
            if (*io_cdm_va) {
                MmFreeContiguousMemorySpecifyCache(*io_cdm_va, *io_cdm_bytes, MmNonCached);
            }
            *io_cdm_va = new_cdm_va;
            *io_cdm_pa = (ULONGLONG)MmGetPhysicalAddress(new_cdm_va).QuadPart;
            *io_cdm_bytes = bigger_cdm;
        }
    }

    UCHAR *slout1 = shmem1 + DADA_OFE_SHMEM_SLOUT_OFF;
    UCHAR *ofe_iq1 = shmem1 + DADA_OFE_SHMEM_IQ_OFF;
    const ULONG ofe_iq1_iova = shmem1_iova + DADA_OFE_SHMEM_IQ_OFF;
    uint32_t cdm_arr_bytes1 = 0u, cdm_tot_bytes1 = 0u;
    if (DadaHfiBuildOfeSlout(slout1, DADA_OFE_SHMEM_SLOUT_BYTES, width, height, out_port, 0u) != 0 ||
        DadaHfiBuildOfeIqSettings(ofe_iq1, DADA_OFE_SHMEM_AUX_BYTES,
                                  DADA_OFE_FMT_MIPI_10, out_port, DADA_OFE_FMT_LINEAR_NV12) != 0 ||
        DadaHfiBuildOfeHostCdm(ofe_iq1 + DADA_OFE_HOST_CDM_IN_IQ_OFF, DADA_OFE_HOST_CDM_TOTAL_BYTES,
                               ofe_iq1_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                               out_port, DADA_OFE_FMT_LINEAR_NV12,
                               &cdm_arr_bytes1, &cdm_tot_bytes1) != 0) {
        st = STATUS_INVALID_PARAMETER;
        goto destroy1;
    }
    DADA_OFE_FRAME_PROCESS *fp1 = (DADA_OFE_FRAME_PROCESS *)(shmem1 + DADA_OFE_SHMEM_FRAME_PROC_OFF);
    if (DadaHfiBuildOfeFrameProcess(fp1, 1u,
                                    DADA_OFE_IN_PORT_FE0, (ULONG)raw_pa,
                                    out_port, (ULONG)nv12_pa, (ULONG)(nv12_pa + y_bytes),
                                    shmem1_iova + DADA_OFE_SHMEM_SLOUT_OFF, DADA_OFE_SHMEM_SLOUT_BYTES,
                                    (ULONG)(*io_cdm_pa), *io_cdm_bytes) != 0 ||
        DadaHfiSetOfeIqSettings(fp1, ofe_iq1_iova, DADA_OFE_IQ_SETTINGS_BYTES) != 0 ||
        DadaHfiSetOfeHostCdm(fp1, ofe_iq1_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                             cdm_arr_bytes1, cdm_tot_bytes1) != 0) {
        st = STATUS_INVALID_PARAMETER;
        goto destroy1;
    }
    fp1->frame_op_mode = OfeOpModeForHandleType(core1->ActiveOfeHandleType);
    fp1->passes[0].pass_hdr[2] = 0u;
    if (DadaHfiValidateOfeFrame(cfg_va, slout1, DADA_OFE_SHMEM_SLOUT_BYTES, fp1,
                                DADA_OFE_IN_PORT_FE0, out_port, 1u) != 0) {
        st = STATUS_INVALID_PARAMETER;
        goto destroy1;
    }
    KeMemoryBarrier();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT fp_cmd;
    DadaHfiBuildDevAsyncIndirect(&fp_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_FRAME_PROCESS, fw_handle,
                                 shmem1_iova + DADA_OFE_SHMEM_FRAME_PROC_OFF,
                                 0x4441444143484E32ULL, 1ULL);
    if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &fp_cmd, sizeof(fp_cmd)) != 0) {
        st = STATUS_IO_DEVICE_ERROR;
        goto destroy1;
    }
    Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
    st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(st)) {
        if (st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
            core1->HwWedged = TRUE;
            goto unlock1;
        }
        goto destroy1;
    }
    if (got >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *fack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        ULONG res = (got >= sizeof(*fack) + 4u) ? *(const ULONG *)(msg_buf + sizeof(*fack)) : 0u;
        if (out_fp_res) *out_fp_res = res;
        if (fack->error_type != 0u || res != 0u) {
            fack_failed1 = HfiFrameErrWedgesHw(fack->error_type, res);
            st = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else {
        core1->HwWedged = TRUE;
        st = STATUS_DATA_ERROR;
    }

destroy1:
    if (!core1->HwWedged && core1->ActiveOfeHandle != 0u) {
        /* Let CAMERA_ICP_1 finish post-frame FrameDone release before DESTROY (avoids basemodule.c:589 race). */
        SleepMs(10u);
        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                    DADA_HFI_OFE_OPCODE_DESTROY, core1->ActiveOfeHandle,
                                    0x4441444144535434ULL, 3ULL, 0x44535434ULL);
        if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
            Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
            NTSTATUS dst_st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, 1000u, msg_buf, sizeof(msg_buf), &got, &other);
            if (!NT_SUCCESS(dst_st) || got < sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) ||
                ((const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf)->error_type != 0u) {
                core1->HwWedged = TRUE;
            }
        }
        core1->ActiveOfeHandle = 0u;
    }
    if (fack_failed1) {
        core1->HwWedged = TRUE;
    }
unlock1:
    if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
    return st;
}

#define DADA_STREAM_IPE_REF_FLAGS     0u
#define DADA_STREAM_IPE_REF_DS_FMT    DADA_OFE_FMT_ARGB_16_16_16_16

static ULONG IpeOutRefMaskForFlags(ULONG ref_flags) {
    /* Bitmask over {0:OUT_REF(1x), 1:OUT_REF_DS_4, 2:OUT_REF_DS_16, 3:OUT_REF_DS_64} */
    ULONG mask = 0u;
    if (ref_flags & 0x0040u) mask |= 0x0Fu;             /* OUT_REF + DS4 + DS16 + DS64 */
    if (ref_flags & 0x0100u) mask |= 0x03u;             /* OUT_REF + DS4 */
    if (ref_flags & 0x0200u) mask |= (1u | 2u | 8u);    /* OUT_REF + DS4 + DS64 */
    return mask;
}

static ULONG IpeInRefMaskForFlags(ULONG ref_flags) {
    /* Bitmask over {0:IN_REF(1x), 1:IN_*DS_4, 2:IN_*DS_16, 3:IN_*DS_64} */
    ULONG mask = 0u;
    if (ref_flags & 0x0010u) mask |= 0x0Fu;             /* IN_REF + DS4 + DS16 + DS64 */
    if (ref_flags & 0x0020u) mask |= (2u | 4u | 8u);    /* IN_DS_4 + DS16 + DS64 */
    if (ref_flags & 0x0100u) mask |= 0x03u;             /* IN_REF + IN_REF_DS_4 */
    return mask;
}

static VOID ComputeIpeRefScratchLayout(ULONG width, ULONG height, ULONG ds_fmt, ULONG plane_mask,
                                       _Out_writes_(8) ULONG *out_offs,
                                       _Out_ ULONG *out_total_bytes) {
    /* Non-overlapping 256B-aligned <4 GiB offsets strictly for enabled ref images (plane_mask bits [3:0]) */
    RtlZeroMemory(out_offs, sizeof(ULONG) * 8u);
    *out_total_bytes = 0u;
    if ((plane_mask & 0x0Fu) == 0u) return;

    const ULONG divs[4] = { 1u, 4u, 16u, 64u };
    const BOOLEAN ds_two_plane = (DadaHfiFormatIsTwoPlane(ds_fmt) != 0);
    ULONG cur = 0u;
    for (ULONG k = 0u; k < 4u; k++) {
        if (!(plane_mask & (1u << k))) continue;
        ULONG rw = (width / divs[k]) & ~1u;
        ULONG rh = (height / divs[k]) & ~1u;
        if (rw < 8u) rw = 8u;
        if (rh < 8u) rh = 8u;
        const ULONG fmt = (k == 0u) ? DADA_OFE_FMT_LINEAR_NV12 : ds_fmt;
        ULONG stride;
        if (fmt == DADA_OFE_FMT_MIPI_10 || fmt == DADA_OFE_FMT_PD_10 || fmt == DADA_OFE_FMT_LINEAR_TP_10) {
            stride = ((rw * 5u + 3u) / 4u + 63u) & ~63u;
        } else if (fmt == DADA_OFE_FMT_LINEAR_P010 || fmt == DADA_OFE_FMT_LINEAR_PLAIN_16) {
            stride = (rw * 2u + 63u) & ~63u;
        } else if (fmt == DADA_OFE_FMT_ARGB_16_16_16_16) {
            stride = (rw * 8u + 63u) & ~63u;
        } else if (fmt == DADA_OFE_FMT_LINEAR_NV12) {
            stride = DadaHfiNv12DmaStride(rw);
        } else {
            stride = (rw + 63u) & ~63u;
        }
        const ULONG y_sz = (stride * rh + 0xFFu) & ~0xFFu;
        const BOOLEAN is_2p = (k == 0u) ? TRUE : ds_two_plane;
        const ULONG uv_sz = is_2p ? (((stride * (rh / 2u)) + 0xFFu) & ~0xFFu) : 0u;
        out_offs[k * 2u + 0u] = cur;
        cur += y_sz;
        if (is_2p) {
            out_offs[k * 2u + 1u] = cur;
            cur += uv_sz;
        } else {
            out_offs[k * 2u + 1u] = 0u;
        }
    }
    *out_total_bytes = (cur + 0xFFFu) & ~0xFFFu;
}

NTSTATUS DadaIspIpeFrame(_In_ const DADA_ISP_IPE_FRAME_REQ *req, _Out_ DADA_ISP_IPE_FRAME_REPLY *reply) {
    const DADA_ISP_IPE_FRAME_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (!AcquireDiagnosticBusyLock()) {
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    const BOOLEAN chain_ofe = ((in_req.Flags & DADA_ISP_IPE_FLAG_CHAIN_OFE) != 0u);
    ISP_CORE_RUNTIME *core0 = &gCores[0]; /* ICP0 / IPE0 (Domain 1) */
    ISP_CORE_RUNTIME *core1 = &gCores[1]; /* ICP1 / OFE  (Domain 4) */
    if (core0->HwWedged || (chain_ofe && core1->HwWedged)) {
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_DEVICE_HARDWARE_ERROR;
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    if (!core0->Booted || !core0->SharedVa || (chain_ofe && (!core1->Booted || !core1->SharedVa))) {
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    PUCHAR csr0 = MapMmio(core0->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    PUCHAR csr1 = chain_ofe ? MapMmio(core1->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE) : NULL;
    if (!csr0 || (chain_ofe && !csr1)) {
        if (csr0) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
        if (csr1) MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    BOOLEAN hfi0_locked = FALSE;

    const ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 10000u) ? in_req.TimeoutMs : 3000u;
    const ULONG width = in_req.Width ? in_req.Width : 2560u;
    const ULONG height = in_req.Height ? in_req.Height : 1920u;
    const ULONG mux_mode = 0u; /* Titan980 (SM8750) hasIcaMux == 0; mux_mode != 0 executes ill in PassManager_ConfigInput */
    const ULONG out_image_id = (in_req.OutPort == 1u) ? DADA_IPE_IMG_OUT_VIDEO : DADA_IPE_IMG_OUT_DISPLAY;
    const ULONG out_stripe_port = (in_req.OutPort == 1u) ? DADA_IPE_STRIPE_PORT_VIDEO_OUT : DADA_IPE_STRIPE_PORT_DISP_OUT;
    if (width < 64u || height < 64u || width > 8192u || height > 8192u ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        if (csr0) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
        if (csr1) MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const ULONG nv12_stride = DadaHfiNv12DmaStride(width);
    const ULONGLONG raw_bytes64 = (((ULONGLONG)width * 5ULL) / 4ULL) * (ULONGLONG)height;
    const ULONGLONG y_bytes64 = (ULONGLONG)nv12_stride * (ULONGLONG)height;
    const ULONGLONG uv_bytes64 = (ULONGLONG)nv12_stride * (ULONGLONG)(height / 2u);
    const ULONGLONG nv12_bytes64 = y_bytes64 + uv_bytes64;
    if (nv12_stride == 0u || raw_bytes64 > 0x20000000ULL || nv12_bytes64 > 0x20000000ULL) {
        if (csr0) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
        if (csr1) MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
        InterlockedExchange(&gIspBusy, 0);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const ULONG raw_bytes = (ULONG)raw_bytes64;
    const ULONG y_bytes = (ULONG)y_bytes64;
    const ULONG uv_bytes = (ULONG)uv_bytes64;
    const ULONG nv12_bytes = (ULONG)nv12_bytes64;
    const ULONG raw_alloc = (raw_bytes + 0x10000u + 0xFFFu) & ~0xFFFu;
    const ULONG nv12_alloc = (nv12_bytes + 0x10000u + 0xFFFu) & ~0xFFFu;
    ISP_CORE_RUNTIME *fault_core = core0;

    const ULONG ds_fmt = ((in_req.Flags >> 16) & 0x3Fu) ? ((in_req.Flags >> 16) & 0x3Fu) : DADA_OFE_FMT_ARGB_16_16_16_16;
    const ULONG req_topo = (in_req.Flags >> 8) & 0xFFu;
    const ULONG topology_type = (in_req.Flags & 0x0080u) ? DADA_IPE_TOPOLOGY_DEFAULT : req_topo;
    const ULONG eff_ref_flags = (in_req.Flags & 0x0070u);
    const ULONG out_ref_mask = IpeOutRefMaskForFlags(eff_ref_flags);
    const ULONG in_ref_mask = IpeInRefMaskForFlags(eff_ref_flags);
    PUCHAR raw_va = NULL;
    PUCHAR in_nv12_va = NULL;
    PUCHAR out_nv12_va = NULL;
    PUCHAR cdm_va = NULL;
    PUCHAR scratch_va = NULL;
    PUCHAR ds64_va = NULL;
    PUCHAR in_ref_va = NULL;
    ULONG cdm_alloc = DADA_ISP_CDM_BUF_BYTES;
    ULONG scratch_alloc = 0u;
    ULONG cfg_scratch_req = 0u;
    ULONG cfg_cdm_req = 0u;
    ULONGLONG scratch_pa = 0ULL;
    ULONG ref_offs[8] = {0};
    ULONG in_ref_offs[8] = {0};
    ULONG ds64_alloc = 0u;
    ULONG in_ref_alloc = 0u;
    ComputeIpeRefScratchLayout(width, height, ds_fmt, out_ref_mask, ref_offs, &ds64_alloc);
    ComputeIpeRefScratchLayout(width, height, ds_fmt, in_ref_mask, in_ref_offs, &in_ref_alloc);

    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS status = STATUS_SUCCESS;
    BOOLEAN smmu_flt_valid = FALSE;
    ISP_SMMU_CB_FAULT_REPLY cb63_flt, cb62_flt;
    RtlZeroMemory(&cb63_flt, sizeof(cb63_flt));
    RtlZeroMemory(&cb62_flt, sizeof(cb62_flt));
    ISP_CAMNOC_NRT_DIAG nrt_diag;
    RtlZeroMemory(&nrt_diag, sizeof(nrt_diag));

    core0->LastNrtErrSeen = FALSE;
    core0->LastNrtErrPtype = 0u;
    core0->LastNrtErrVld = 0u;
    core0->LastNrtErrLog0 = 0u;
    core0->LastNrtErrLog1 = 0u;
    core1->LastNrtErrSeen = FALSE;
    core1->LastNrtErrPtype = 0u;
    core1->LastNrtErrVld = 0u;
    core1->LastNrtErrLog0 = 0u;
    core1->LastNrtErrLog1 = 0u;

    /* Step 1: Allocate <4 GiB contiguous DMA buffers: MmCached for frames/ref, MmNonCached for CDM (matches SharedVa & cdm.c) */
    reply->Step = 1u;
    in_nv12_va = AllocateIcpDma(nv12_alloc, MmCached);
    out_nv12_va = AllocateIcpDma(nv12_alloc, MmCached);
    cdm_va = AllocateIcpDma(DADA_ISP_CDM_BUF_BYTES, MmNonCached);
    if (ds64_alloc > 0u) {
        ds64_va = AllocateIcpDma(ds64_alloc, MmCached);
    }
    if (in_ref_alloc > 0u) {
        in_ref_va = AllocateIcpDma(in_ref_alloc, MmCached);
    }
    if (chain_ofe) {
        raw_va = AllocateIcpDma(raw_alloc, MmCached);
    }
    if (!in_nv12_va || !out_nv12_va || !cdm_va ||
        (ds64_alloc > 0u && !ds64_va) || (in_ref_alloc > 0u && !in_ref_va) || (chain_ofe && !raw_va)) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }

    const ULONGLONG in_pa_base = (ULONGLONG)MmGetPhysicalAddress(in_nv12_va).QuadPart;
    const ULONGLONG out_pa_base = (ULONGLONG)MmGetPhysicalAddress(out_nv12_va).QuadPart;
    ULONGLONG cdm_pa = (ULONGLONG)MmGetPhysicalAddress(cdm_va).QuadPart;
    const ULONGLONG ds64_pa = ds64_va ? (ULONGLONG)MmGetPhysicalAddress(ds64_va).QuadPart : 0ULL;
    const ULONGLONG in_ref_pa = in_ref_va ? (ULONGLONG)MmGetPhysicalAddress(in_ref_va).QuadPart : 0ULL;
    const ULONGLONG raw_pa_base = chain_ofe ? (ULONGLONG)MmGetPhysicalAddress(raw_va).QuadPart : 0ULL;
    const ULONG pa8_off = (in_req.Flags & DADA_ISP_IPE_FLAG_PA8_CROSS) ? 0x100u : 0u;
    const ULONGLONG in_pa = (in_pa_base + pa8_off);
    const ULONGLONG out_pa = (out_pa_base + pa8_off);
    if (!NT_SUCCESS(EnsureSmmuCameraConfigured())) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto cleanup;
    }
    const ULONGLONG raw_pa = raw_pa_base + pa8_off;
    reply->InPhys = in_pa;
    reply->OutPhys = out_pa;
    RtlZeroMemory(in_nv12_va, nv12_alloc);
    RtlZeroMemory(out_nv12_va, nv12_alloc);
    RtlZeroMemory(cdm_va, DADA_ISP_CDM_BUF_BYTES);
    if (ds64_va) RtlZeroMemory(ds64_va, ds64_alloc);
    if (in_ref_va) RtlZeroMemory(in_ref_va, in_ref_alloc);
    UCHAR *in_data = in_nv12_va + pa8_off;
    UCHAR *out_data = out_nv12_va + pa8_off;
    /* Fill output NV12 payload with 0xAA sentinel before DMA submit to distinguish "WE wrote 0x00" vs "WE never touched out_pa" */
    RtlFillMemory(out_data, nv12_bytes, 0xAAu);
    ULONG sent_y_chg = 0u, sent_uv_chg = 0u;
    UCHAR sent_b0 = 0xAAu, sent_b1 = 0xAAu;

    if (chain_ofe) {
        RtlZeroMemory(raw_va, raw_alloc);
        UCHAR *raw_data = raw_va + pa8_off;
        if (in_req.Flags & DADA_ISP_IPE_FLAG_SYNTHETIC) {
            FillSyntheticRaw10Pattern(raw_data, width, height);
        } else {
            status = LoadCapturedRaw10(raw_data, raw_bytes);
            if (!NT_SUCCESS(status)) goto cleanup;
        }
        StreamCacheCleanInvalidate(raw_va, raw_alloc);
        StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc);
        KeMemoryBarrier();

        /* Step 2: Run OFE on ICP1 (RAW10 -> intermediate NV12 in in_data) */
        reply->Step = 2u;
        ULONG ofe_cfg_rc = 0u, ofe_fp_res = 0u;
        status = RunOfePassOnIcp1(csr1, timeout_ms, width, height,
                                  DADA_OFE_OUT_PORT_VIDEO_FULL, raw_pa, in_pa,
                                  &cdm_va, &cdm_pa, &cdm_alloc,
                                  &reply->OfeHandle, &ofe_cfg_rc, &ofe_fp_res);
        if (!NT_SUCCESS(status)) {
            fault_core = core1;
            if (status == STATUS_IO_TIMEOUT || core1->HwWedged) goto emergency_shutdown;
            goto cleanup;
        }
        StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc);
        for (ULONG i = 0u; i + 4u <= y_bytes; i += 4u) {
            if (*(const ULONG *)(in_data + i) != 0u) reply->OfeNonZeroY += 4u;
        }
        for (ULONG i = 0u; i + 4u <= uv_bytes; i += 4u) {
            if (*(const ULONG *)(in_data + y_bytes + i) != 0u) reply->OfeNonZeroUV += 4u;
        }
        if (reply->OfeNonZeroY == 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto cleanup;
        }
        RtlZeroMemory(cdm_va, cdm_alloc);
    } else {
        for (ULONG i = 0u; i < y_bytes; i++) in_data[i] = (UCHAR)(0x20u + (i & 0x7Fu));
        for (ULONG i = 0u; i < uv_bytes; i++) in_data[y_bytes + i] = 0x80u;
    }
    StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc);
    StreamCacheCleanInvalidate(out_nv12_va, nv12_alloc);
    if (ds64_va) StreamCacheCleanInvalidate(ds64_va, ds64_alloc);
    if (in_ref_va) StreamCacheCleanInvalidate(in_ref_va, in_ref_alloc);
    KeMemoryBarrier();

    /* Step 3: Ensure ICP0 HFI SYS_INIT + UBWC_CONFIG_EX + DBG_Q */
    reply->Step = 3u;
    if (gHfiLocks[0] != NULL) {
        WdfWaitLockAcquire(gHfiLocks[0], NULL);
        hfi0_locked = TRUE;
    }
    status = EnsureCoreHfiReady(core0, csr0, timeout_ms, NULL);
    if (!NT_SUCCESS(status)) {
        if (status == STATUS_IO_TIMEOUT) {
            fault_core = core0;
            core0->HwWedged = TRUE;
            goto emergency_shutdown;
        }
        goto cleanup;
    }

    /* Step 4: Create IPE handle on ICP0 (Domain 1: NRT default, or RT when Flags & 0x0008u) */
    reply->Step = 4u;
    const BOOLEAN use_rt = (in_req.Flags & DADA_ISP_IPE_FLAG_OPMODE_RT) != 0u;
    const ULONG ipe_handle_type = use_rt ? DADA_HFI_HANDLE_TYPE_RT : DADA_HFI_HANDLE_TYPE_NRT;
    const ULONG ipe_op_mode = use_rt ? DADA_IPE_OPMODE_RT : DADA_IPE_OPMODE_NRT;
    ULONG ipe_handle = core0->ActiveIpeHandle;
    if (ipe_handle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_IPEBPS_CREATE_HANDLE, ipe_handle_type,
                                 0x4441444149504531ULL, 1ULL);
        if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            status = STATUS_IO_DEVICE_ERROR;
            goto cleanup;
        }
        Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
        status = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
        if (!NT_SUCCESS(status) || got < sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) {
            if (status == STATUS_IO_TIMEOUT || core0->HwWedged) {
                fault_core = core0;
                core0->HwWedged = TRUE;
                goto emergency_shutdown;
            }
            if (NT_SUCCESS(status)) status = STATUS_DATA_ERROR;
            goto cleanup;
        }
        const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
        reply->IpeHandle = ch_ack->handle;
        if (ch_ack->error_type != 0u || ch_ack->handle == 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto cleanup;
        }
        ipe_handle = ch_ack->handle;
        core0->ActiveIpeHandle = ipe_handle;
    } else {
        reply->IpeHandle = ipe_handle;
    }

    /* Step 5: Send IPE_CONFIG_IO */
    reply->Step = 5u;
    BOOLEAN fack_failed0 = FALSE;
    UCHAR *shmem0 = core0->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
    const ULONG shmem0_iova = core0->HfiLayout.shared_mem_iova;
    DADA_IPE_CONFIG_IO *cfg0 = (DADA_IPE_CONFIG_IO *)(shmem0 + DADA_IPE_SHMEM_CONFIG_IO_OFF);
    if (DadaHfiBuildIpeConfigIo(cfg0, width, height, out_image_id, mux_mode, 0x4950454346473031ULL) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_ipe_handle;
    }
    cfg0->cmd_data.mux_mode = 0u;
    cfg0->cmd_data.topology_type = topology_type;
    if (eff_ref_flags != 0u) {
        if (DadaHfiConfigureIpeRefImages(cfg0, width, height, ds_fmt, eff_ref_flags) != 0) {
            status = STATUS_INVALID_PARAMETER;
            goto destroy_ipe_handle;
        }
        /* Preserve caller-specified non-default topology if explicitly requested alongside ref flags */
        if (req_topo != 0u && !(in_req.Flags & 0x0080u)) {
            cfg0->cmd_data.topology_type = topology_type;
        }
    }
    KeMemoryBarrier();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg0_cmd;
    DadaHfiBuildDevAsyncIndirect(&cfg0_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_IPE_OPCODE_CONFIG_IO, ipe_handle,
                                 shmem0_iova + DADA_IPE_SHMEM_CONFIG_IO_OFF,
                                 0x4441444149434631ULL, 1ULL);
    if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg0_cmd, sizeof(cfg0_cmd)) != 0) {
        status = STATUS_IO_DEVICE_ERROR;
        goto destroy_ipe_handle;
    }
    Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
    status = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(status) || got < sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        if (status == STATUS_IO_TIMEOUT || core0->HwWedged) {
            fault_core = core0;
            goto emergency_shutdown;
        }
        if (NT_SUCCESS(status)) status = STATUS_DATA_ERROR;
        goto destroy_ipe_handle;
    }
    {
        uint32_t cfg_err = 0u, cfg_rc = 0u, scratch_req = 0u, cdm_req = 0u;
        if (DadaHfiParseIpeConfigIoAck(msg_buf, got, &cfg_err, &cfg_rc, &scratch_req, &cdm_req) != 0) {
            status = STATUS_DATA_ERROR;
            goto destroy_ipe_handle;
        }
        cfg_scratch_req = scratch_req;
        cfg_cdm_req = cdm_req;
        reply->ConfigErrType = cfg_err;
        reply->ConfigRc = cfg_rc;
        DbgPrint("dada_isp: IPE_CONFIG_IO err=%u rc=0x%08x scratchReq=%u cdmReq=%u\n",
                 cfg_err, cfg_rc, cfg_scratch_req, cfg_cdm_req);
        if (cfg_err != 0u || cfg_rc != 0u) {
            status = STATUS_DEVICE_HARDWARE_ERROR;
            goto destroy_ipe_handle;
        }
    }
    if (in_req.Flags & DADA_ISP_IPE_FLAG_CFG_ONLY) {
        goto destroy_ipe_handle;
    }

    /* Step 6: Allocate dedicated IPE scratch buffer (from IPE_CONFIG_IO scratchMemSize) and grow
     * cdmBuffer if needed so buffers[DADA_IPE_IMG_SCRATCH] never aliases or overflows cdm_va. */
    if (cfg_scratch_req > DADA_IPE_SCRATCH_MAX_BYTES || cfg_cdm_req > DADA_ISP_CDM_BUF_MAX_BYTES) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto destroy_ipe_handle;
    }
    scratch_alloc = NormalizeIpeScratchBytes(cfg_scratch_req);
    scratch_va = AllocateIcpDma(scratch_alloc, MmCached);
    if (!scratch_va) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto destroy_ipe_handle;
    }
    scratch_pa = (ULONGLONG)MmGetPhysicalAddress(scratch_va).QuadPart;
    RtlZeroMemory(scratch_va, scratch_alloc);
    StreamCacheCleanInvalidate(scratch_va, scratch_alloc);
    if (cfg_cdm_req > cdm_alloc) {
        const ULONG bigger_cdm = NormalizeCdmBufBytes(cfg_cdm_req);
        PUCHAR new_cdm_va = AllocateIcpDma(bigger_cdm, MmNonCached);
        if (!new_cdm_va) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto destroy_ipe_handle;
        }
        RtlZeroMemory(new_cdm_va, bigger_cdm);
        MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
        cdm_va = new_cdm_va;
        cdm_pa = (ULONGLONG)MmGetPhysicalAddress(cdm_va).QuadPart;
        cdm_alloc = bigger_cdm;
    }

    /* Stage IPE slout + iqSettings + ica_geo_params + IPE_FRAME_PROCESS and execute on ICP0 */
    reply->Step = 6u;
    UCHAR *slout0 = shmem0 + DADA_IPE_SHMEM_SLOUT_OFF;
    UCHAR *iq0 = shmem0 + DADA_IPE_SHMEM_IQ_OFF;
    RtlZeroMemory(iq0, DADA_IPE_SHMEM_IQ_BYTES);
    if (DadaHfiBuildIpeIqSettings(iq0, DADA_IPE_SHMEM_IQ_BYTES, width, height, width, height) != 0 ||
        DadaHfiBuildIpeSlout(slout0, DADA_IPE_SHMEM_SLOUT_BYTES, width, height, out_stripe_port) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_ipe_handle;
    }

    DADA_IPE_FRAME_PROCESS *fp0 = (DADA_IPE_FRAME_PROCESS *)(shmem0 + DADA_IPE_SHMEM_FRAME_PROC_OFF);
    const BOOLEAN ds_2p = (DadaHfiFormatIsTwoPlane(ds_fmt) != 0);
    if (DadaHfiBuildIpeFrameProcess(fp0, 1u,
                                    (ULONG)in_pa, (ULONG)(in_pa + y_bytes),
                                    out_image_id, (ULONG)out_pa, (ULONG)(out_pa + y_bytes),
                                    shmem0_iova + DADA_IPE_SHMEM_SLOUT_OFF,
                                    shmem0_iova + DADA_IPE_SHMEM_IQ_OFF,
                                    (ULONG)cdm_pa, cdm_alloc,
                                    0x4950454650303031ULL) != 0 ||
        DadaHfiSetIpeScratchBuffer(fp0, (ULONG)scratch_pa) != 0 ||
        ((cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF].format != 0u)
             ? (ds64_pa == 0ULL ||
                DadaHfiSetIpeRefBuffers(fp0,
                                        (ULONG)(ds64_pa + ref_offs[0]), (ULONG)(ds64_pa + ref_offs[1]),
                                        (ULONG)(ds64_pa + ref_offs[2]), ds_2p ? (ULONG)(ds64_pa + ref_offs[3]) : 0u,
                                        (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_16].format != 0u) ? (ULONG)(ds64_pa + ref_offs[4]) : (ULONG)(ds64_pa + ref_offs[2]),
                                        (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_16].format != 0u && ds_2p) ? (ULONG)(ds64_pa + ref_offs[5]) : 0u,
                                        (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_64].format != 0u) ? (ULONG)(ds64_pa + ref_offs[6]) : (ULONG)(ds64_pa + ref_offs[2]),
                                        (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_64].format != 0u && ds_2p) ? (ULONG)(ds64_pa + ref_offs[7]) : 0u) != 0)
             : (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_64].format != 0u &&
                (ds64_pa == 0ULL || DadaHfiSetIpeRefDs64Buffer(fp0, (ULONG)(ds64_pa + ref_offs[6])) != 0))) ||
        ((cfg0->cmd_data.images[DADA_IPE_IMG_IN_DS_4].format != 0u) &&
         (in_ref_pa == 0ULL ||
          DadaHfiSetIpeInDsBuffers(fp0,
                                   (ULONG)(in_ref_pa + in_ref_offs[2]), ds_2p ? (ULONG)(in_ref_pa + in_ref_offs[3]) : 0u,
                                   (ULONG)(in_ref_pa + in_ref_offs[4]), ds_2p ? (ULONG)(in_ref_pa + in_ref_offs[5]) : 0u,
                                   (ULONG)(in_ref_pa + in_ref_offs[6]), ds_2p ? (ULONG)(in_ref_pa + in_ref_offs[7]) : 0u) != 0)) ||
        ((cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF].format != 0u) &&
         (in_ref_pa == 0ULL ||
          DadaHfiSetIpeInRefBuffers(fp0,
                                    (ULONG)(in_ref_pa + in_ref_offs[0]), (ULONG)(in_ref_pa + in_ref_offs[1]),
                                    (ULONG)(in_ref_pa + in_ref_offs[2]), ds_2p ? (ULONG)(in_ref_pa + in_ref_offs[3]) : 0u,
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_16].format != 0u) ? (ULONG)(in_ref_pa + in_ref_offs[4]) : (ULONG)(in_ref_pa + in_ref_offs[2]),
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_16].format != 0u && ds_2p) ? (ULONG)(in_ref_pa + in_ref_offs[5]) : 0u,
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_64].format != 0u) ? (ULONG)(in_ref_pa + in_ref_offs[6]) : (ULONG)(in_ref_pa + in_ref_offs[2]),
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_64].format != 0u && ds_2p) ? (ULONG)(in_ref_pa + in_ref_offs[7]) : 0u) != 0)) ||
        DadaHfiSetIpeIcaGeo(fp0, width, height, 0u, 0u, width, height, width, height) != 0) {
        status = STATUS_INVALID_PARAMETER;
        goto destroy_ipe_handle;
    }
    fp0->cmd_data.frame_op_mode = ipe_op_mode;
    StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc);
    StreamCacheCleanInvalidate(out_nv12_va, nv12_alloc);
    KeMemoryBarrier();

    /* Abort cleanly before real IPE HW/CDM DMA if SF QTB ATOS preflight failed */
    if (gIcpBus.SfTbuStatus != STATUS_NOT_SUPPORTED && !NT_SUCCESS(gIcpBus.SfTbuStatus)) {
        DbgPrint("dada_isp: IPE aborting before DMA: SF QTB ATOS failed 0x%08x\n", (ULONG)gIcpBus.SfTbuStatus);
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto destroy_ipe_handle;
    }

    /* Clear stale CAMNOC_NRT error (only writes ERR_CLR if vld & 1) before HOST2ICPINT; ZERO SMMU writes while ICP is live */
    CamnocNrtClearStaleErr();

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT fp0_cmd;
    DadaHfiBuildDevAsyncIndirect(&fp0_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_IPE_OPCODE_FRAME_PROCESS, ipe_handle,
                                 shmem0_iova + DADA_IPE_SHMEM_FRAME_PROC_OFF,
                                 0x4441444149465031ULL, 1ULL);
    if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &fp0_cmd, sizeof(fp0_cmd)) != 0) {
        status = STATUS_IO_DEVICE_ERROR;
        goto destroy_ipe_handle;
    }
    Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
    status = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (!NT_SUCCESS(status)) {
        reply->FrameAckType = other;
        goto emergency_shutdown;
    }
    if (got >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *fack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        reply->FrameAckType = fack->packet_type;
        reply->FrameErrType = fack->error_type;
        if (got >= sizeof(*fack) + 4u) reply->FrameResult = *(const ULONG *)(msg_buf + sizeof(*fack));
        if (fack->error_type != 0u || reply->FrameResult != 0u) {
            fack_failed0 = HfiFrameErrWedgesHw(fack->error_type, reply->FrameResult);
            status = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else {
        core0->HwWedged = TRUE;
        status = STATUS_DATA_ERROR;
    }

    /* Step 7: Inspect output NV12 in RAM (file writes happen in cleanup: outside gHfiLocks[0]) */
    reply->Step = 7u;
    StreamCacheCleanInvalidate(out_nv12_va, nv12_alloc);
    KeMemoryBarrier();
    for (ULONG i = 0u; i < y_bytes; i++) {
        const UCHAR v = out_data[i];
        if (v != 0xAAu) {
            sent_y_chg++;
            if (v != 0x00u) reply->NonZeroY++;
        }
    }
    for (ULONG i = 0u; i < uv_bytes; i++) {
        const UCHAR v = out_data[y_bytes + i];
        if (v != 0xAAu) {
            sent_uv_chg++;
            if (v != 0x00u) reply->NonZeroUV++;
        }
    }
    sent_b0 = out_data[0];
    sent_b1 = (nv12_bytes > 1u) ? out_data[1] : 0u;
    DbgPrint("dada_isp: IPE sentinel out_pa=0x%llx yChg=%u/%u uvChg=%u/%u nzY=%u nzUV=%u b0=0x%02x b1=0x%02x\n",
             out_pa, sent_y_chg, y_bytes, sent_uv_chg, uv_bytes, reply->NonZeroY, reply->NonZeroUV, sent_b0, sent_b1);
    CamnocNrtReadDiag(&nrt_diag);
    if (nrt_diag.Valid) {
        DbgPrint("dada_isp: IPE CAMNOC_NRT ctl=0x%08x vld=0x%08x e0..5=%08x %08x %08x %08x %08x %08x\n",
                 nrt_diag.MainCtl, nrt_diag.ErrVld,
                 nrt_diag.ErrLog[0], nrt_diag.ErrLog[1], nrt_diag.ErrLog[2],
                 nrt_diag.ErrLog[3], nrt_diag.ErrLog[4], nrt_diag.ErrLog[5]);
    }
    if (NT_SUCCESS(SmmuQueryDualCbFaults(FALSE, &cb63_flt, &cb62_flt))) {
        smmu_flt_valid = TRUE;
        DbgPrint("dada_isp: IPE SMMU cb63(sc=0x%08x,fsr=0x%08x,far=0x%016llx,syn=0x%08x) cb62(sc=0x%08x,fsr=0x%08x,far=0x%016llx,syn=0x%08x) gf=0x%08x gfar=0x%016llx ovl=%u\n",
                 cb63_flt.Sctlr, cb63_flt.Fsr, cb63_flt.Far, cb63_flt.Fsynr0,
                 cb62_flt.Sctlr, cb62_flt.Fsr, cb62_flt.Far, cb62_flt.Fsynr0,
                 cb63_flt.Gfsr, cb63_flt.Gfar, cb63_flt.OverlappingSmrCount);
    }

destroy_ipe_handle:
    if (!core0->HwWedged && core0->ActiveIpeHandle != 0u) {
        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                    DADA_HFI_IPE_OPCODE_DESTROY, core0->ActiveIpeHandle,
                                    0x4441444149445331ULL, 3ULL, 0x49445331ULL);
        if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
            Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
            ULONG dgot = 0u, dother = 0u;
            NTSTATUS dst_st = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK, 1000u,
                                               msg_buf, sizeof(msg_buf), &dgot, &dother);
            if (NT_SUCCESS(dst_st) && dgot >= sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR)) {
                const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *dack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
                reply->DestroyAckType = dack->packet_type;
                reply->DestroyErrType = dack->error_type;
                if (dack->error_type != 0u) core0->HwWedged = TRUE;
            } else {
                reply->DestroyAckType = dother;
                core0->HwWedged = TRUE;
            }
        }
        core0->ActiveIpeHandle = 0u;
    } else {
        core0->ActiveIpeHandle = 0u;
    }
    if (fack_failed0) {
        core0->HwWedged = TRUE;
    }
    goto cleanup;

emergency_shutdown:
    {
        /* NEVER call PAS_SHUTDOWN or DadaIspIcpBusRelease() after timeout/WDT_BITE or in-flight HW fault;
         * mark the faulted core wedged, snapshot diagnostics, and leave power/NOC rails intact. */
        if (fault_core != NULL) {
            fault_core->HwWedged = TRUE;
        } else {
            core0->HwWedged = TRUE;
        }
        UCHAR *dbg_snap = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_HFI_DBG_Q_BYTES, 'sDdI');
        ULONG dbg_bytes = 0u;
        const ULONG fault_idx = (fault_core && fault_core->CoreIndex <= 1u) ? fault_core->CoreIndex : 0u;
        if (!hfi0_locked && gHfiLocks[fault_idx] != NULL) {
            WdfWaitLockAcquire(gHfiLocks[fault_idx], NULL);
        }
        DADA_HFI_Q_HDR *dbg_q = (fault_core && fault_core->SharedVa)
                                    ? DadaHfiGetQueueHeader(fault_core->SharedVa, DADA_HFI_Q_DBG_INDEX)
                                    : NULL;
        if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
            dbg_bytes = dbg_q->qhdr_write_idx * 4u;
            if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
            reply->DbgBytesTotal = dbg_bytes;
        }
        if (dbg_snap && dbg_bytes > 0u && fault_core && fault_core->SharedVa) {
            RtlCopyMemory(dbg_snap, fault_core->SharedVa + DADA_HFI_DBG_RING_OFFSET, DADA_HFI_DBG_Q_BYTES);
        }
        if (hfi0_locked) {
            WdfWaitLockRelease(gHfiLocks[0]);
            hfi0_locked = FALSE;
        } else if (gHfiLocks[fault_idx] != NULL) {
            WdfWaitLockRelease(gHfiLocks[fault_idx]);
        }
        if (csr0) { MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE); csr0 = NULL; }
        if (csr1) { MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE); csr1 = NULL; }
        {
            ISP_CORE_RUNTIME *nrt_core = (fault_core != NULL) ? fault_core : core0;
            PersistNrtDiagTrace(nrt_core->LastNrtErrSeen ? "IPE_NRT_ERR" : "IPE_EMERG_FP",
                                nrt_core->LastNrtErrSeen ? nrt_core->LastNrtErrPtype : (ULONG)status,
                                nrt_core->LastNrtErrSeen ? nrt_core->LastNrtErrVld : other);
        }
        DbgPrint("dada_isp: IPE emergency_shutdown core=%u step=%u st=0x%08x ack=0x%08x dbg=%u (HwWedged=1, bus kept active)\n",
                 fault_idx, reply->Step, (ULONG)status, reply->FrameAckType, dbg_bytes);
        (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_cdm.bin", cdm_va, cdm_alloc);
        if (fault_core == core1 && core1->SharedVa) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_bl.bin",
                                  core1->SharedVa + DADA_HFI_SEC_HEAP_OFFSET, 0x20000u);
        }
        if (dbg_snap) {
            if (dbg_bytes > 0u && SaveRawDebugRingToFile(dbg_snap, dbg_bytes,
                    L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_dbg.log", reply->DebugLog)) {
                reply->LogSavedOk = 1u;
            }
            ExFreePool(dbg_snap);
        }
        if (!nrt_diag.Valid) {
            CamnocNrtReadDiag(&nrt_diag);
        }
        if (!smmu_flt_valid && NT_SUCCESS(SmmuQueryDualCbFaults(FALSE, &cb63_flt, &cb62_flt))) {
            smmu_flt_valid = TRUE;
        }
        if (smmu_flt_valid) {
            PrependSmmuFaultTag(reply->DebugLog, &cb63_flt, &cb62_flt, 0u);
        }
        if (nrt_diag.Valid) {
            PrependNrtTag(reply->DebugLog, &nrt_diag);
        }
        if (reply->Step >= 5u) {
            UCHAR cfg_tag[64] = {0};
            ULONG pos = 0u;
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, "CFG[scr=");
            AppendHex32(cfg_tag, sizeof(cfg_tag), &pos, cfg_scratch_req);
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, ",cdm=");
            AppendHex32(cfg_tag, sizeof(cfg_tag), &pos, cfg_cdm_req);
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, "] ");
            PrependTagBuf(reply->DebugLog, cfg_tag, pos);
        }
        if (reply->Step < 6u && !(chain_ofe && reply->Step == 2u)) {
            if (in_ref_va)   { StreamCacheCleanInvalidate(in_ref_va, in_ref_alloc); MmFreeContiguousMemorySpecifyCache(in_ref_va, in_ref_alloc, MmCached); }
            if (ds64_va)     { StreamCacheCleanInvalidate(ds64_va, ds64_alloc); MmFreeContiguousMemorySpecifyCache(ds64_va, ds64_alloc, MmCached); }
            if (scratch_va)  { StreamCacheCleanInvalidate(scratch_va, scratch_alloc); MmFreeContiguousMemorySpecifyCache(scratch_va, scratch_alloc, MmCached); }
            if (cdm_va)      MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
            if (out_nv12_va) { StreamCacheCleanInvalidate(out_nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(out_nv12_va, nv12_alloc, MmCached); }
            if (in_nv12_va)  { StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(in_nv12_va, nv12_alloc, MmCached); }
            if (raw_va)      { StreamCacheCleanInvalidate(raw_va, raw_alloc); MmFreeContiguousMemorySpecifyCache(raw_va, raw_alloc, MmCached); }
        }
        reply->NtStatus = status;
        InterlockedExchange(&gIspBusy, 0);
        return status;
    }

cleanup:
    {
        ISP_CORE_RUNTIME *log_core = (fault_core && fault_core->SharedVa) ? fault_core : core0;
        const ULONG log_idx = (log_core && log_core->CoreIndex <= 1u) ? log_core->CoreIndex : 0u;
        UCHAR *dbg_snap = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_HFI_DBG_Q_BYTES, 'sDdI');
        ULONG dbg_bytes = 0u;
        BOOLEAN extra_lock = FALSE;
        if (!hfi0_locked && gHfiLocks[log_idx] != NULL) {
            WdfWaitLockAcquire(gHfiLocks[log_idx], NULL);
            extra_lock = TRUE;
        }
        DADA_HFI_Q_HDR *dbg_q = (log_core && log_core->SharedVa)
                                    ? DadaHfiGetQueueHeader(log_core->SharedVa, DADA_HFI_Q_DBG_INDEX)
                                    : NULL;
        if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
            dbg_bytes = dbg_q->qhdr_write_idx * 4u;
            if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
        }
        reply->DbgBytesTotal = dbg_bytes;
        if (dbg_snap && dbg_bytes > 0u && log_core && log_core->SharedVa) {
            RtlCopyMemory(dbg_snap, log_core->SharedVa + DADA_HFI_DBG_RING_OFFSET, DADA_HFI_DBG_Q_BYTES);
        } else if (log_core && dbg_bytes == 0u) {
            CaptureCoreDebugLog(log_core);
            RtlCopyMemory(reply->DebugLog, log_core->State.SfrMessage, sizeof(reply->DebugLog));
        }
        if (hfi0_locked) {
            WdfWaitLockRelease(gHfiLocks[0]);
            hfi0_locked = FALSE;
        } else if (extra_lock) {
            WdfWaitLockRelease(gHfiLocks[log_idx]);
        }
        if (csr1) {
            ULONG ob_irq = Rd32(csr1, ICP_CSR_OB_IRQ_STATUS);
            if (ob_irq) {
                Wr32(csr1, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
                Wr32(csr1, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
            }
            MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
            csr1 = NULL;
        }
        if (csr0) {
            ULONG ob_irq = Rd32(csr0, ICP_CSR_OB_IRQ_STATUS);
            if (ob_irq) {
                Wr32(csr0, ICP_CSR_OB_IRQ_CLEAR, ob_irq);
                Wr32(csr0, ICP_CSR_OB_IRQ_CMD, ICP_V2_1_IRQ_CLEAR_CMD);
            }
            MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
            csr0 = NULL;
        }
        if (reply->Step >= 6u || (log_core && log_core->LastNrtErrSeen)) {
            const BOOLEAN saw_nrt = (log_core && log_core->LastNrtErrSeen);
            PersistNrtDiagTrace(saw_nrt ? "IPE_NRT_ERR" : "IPE_POST_FP",
                                saw_nrt ? log_core->LastNrtErrPtype : (ULONG)status,
                                saw_nrt ? log_core->LastNrtErrVld : other);
        }
        if (reply->Step >= 6u && cdm_va) {
            (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_cdm.bin", cdm_va, cdm_alloc);
        }
        if (dbg_snap) {
            if (dbg_bytes > 0u && SaveRawDebugRingToFile(dbg_snap, dbg_bytes,
                    L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_dbg.log", reply->DebugLog)) {
                reply->LogSavedOk = 1u;
            }
            ExFreePool(dbg_snap);
        }
        if (smmu_flt_valid) {
            PrependSmmuFaultTag(reply->DebugLog, &cb63_flt, &cb62_flt, 0u);
        }
        if (nrt_diag.Valid) {
            PrependNrtTag(reply->DebugLog, &nrt_diag);
        }
        if (reply->Step >= 5u) {
            UCHAR cfg_tag[64] = {0};
            ULONG pos = 0u;
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, "CFG[scr=");
            AppendHex32(cfg_tag, sizeof(cfg_tag), &pos, cfg_scratch_req);
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, ",cdm=");
            AppendHex32(cfg_tag, sizeof(cfg_tag), &pos, cfg_cdm_req);
            AppendAsciiStr(cfg_tag, sizeof(cfg_tag), &pos, "] ");
            PrependTagBuf(reply->DebugLog, cfg_tag, pos);
        }
        if (reply->Step >= 7u) {
            PrependSentinelTag(reply->DebugLog, sent_y_chg, sent_uv_chg, sent_b0, sent_b1);
        }
        if (reply->Step >= 7u && NT_SUCCESS(status) &&
            DadaHfiNv12Ready(reply->FrameAckType, reply->FrameErrType, reply->FrameResult,
                             sent_y_chg, sent_uv_chg)) {
            if (NT_SUCCESS(WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_out_nv12.bin", out_data, nv12_bytes))) {
                reply->Nv12SavedOk = 1u;
            }
        }
    }
    {
        const BOOLEAN hw_fault_dma_exposed =
            (core0->HwWedged && reply->Step >= 6u) ||
            (chain_ofe && core1->HwWedged && reply->Step >= 2u);
        if (!hw_fault_dma_exposed) {
            if (reply->Step >= 6u || (chain_ofe && reply->Step >= 2u)) {
                KeMemoryBarrier();
                SleepMs(5u);
            }
            if (in_ref_va)   { StreamCacheCleanInvalidate(in_ref_va, in_ref_alloc); MmFreeContiguousMemorySpecifyCache(in_ref_va, in_ref_alloc, MmCached); }
            if (ds64_va)     { StreamCacheCleanInvalidate(ds64_va, ds64_alloc); MmFreeContiguousMemorySpecifyCache(ds64_va, ds64_alloc, MmCached); }
            if (scratch_va)  { StreamCacheCleanInvalidate(scratch_va, scratch_alloc); MmFreeContiguousMemorySpecifyCache(scratch_va, scratch_alloc, MmCached); }
            if (cdm_va)      MmFreeContiguousMemorySpecifyCache(cdm_va, cdm_alloc, MmNonCached);
            if (out_nv12_va) { StreamCacheCleanInvalidate(out_nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(out_nv12_va, nv12_alloc, MmCached); }
            if (in_nv12_va)  { StreamCacheCleanInvalidate(in_nv12_va, nv12_alloc); MmFreeContiguousMemorySpecifyCache(in_nv12_va, nv12_alloc, MmCached); }
            if (raw_va)      { StreamCacheCleanInvalidate(raw_va, raw_alloc); MmFreeContiguousMemorySpecifyCache(raw_va, raw_alloc, MmCached); }
        }
    }
    reply->NtStatus = status;
    InterlockedExchange(&gIspBusy, 0);
    return status;
}

static NTSTATUS ShutdownIcpInternal(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    NTSTATUS overall = STATUS_SUCCESS;
    for (ULONG i = 0; i < 2u; i++) {
        if (core_mask != DADA_ISP_CORE_BOTH && core_mask != i) continue;
        ISP_CORE_RUNTIME *core = &gCores[i];
        if (gHfiLocks[i] != NULL) WdfWaitLockAcquire(gHfiLocks[i], NULL);
        if (core->Booted) {
            if (i == 0u && core->ActiveIpeHandle != 0u) {
                if (!core->HwWedged && core->SysInitDone && core->SharedVa) {
                    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
                    if (csr) {
                        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
                        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                                    DADA_HFI_IPE_OPCODE_DESTROY, core->ActiveIpeHandle,
                                                    0x4441444149445330ULL, 3ULL, 0x49445330ULL);
                        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
                            UCHAR tmp[128];
                            ULONG got = 0u, other = 0u;
                            Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
                            NTSTATUS dst_st = HfiWaitForPacket(core, csr, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK, 300u, tmp, sizeof(tmp), &got, &other);
                            if (dst_st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
                                core->HwWedged = TRUE;
                            }
                        }
                        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
                    }
                }
                core->ActiveIpeHandle = 0u;
            } else if (i == 1u && core->ActiveOfeHandle != 0u) {
                if (!core->HwWedged && core->SysInitDone && core->SharedVa) {
                    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
                    if (csr) {
                        DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
                        DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                                    DADA_HFI_OFE_OPCODE_DESTROY, core->ActiveOfeHandle,
                                                    0x4441444144535432ULL, 3ULL, 0x44535432ULL);
                        if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
                            UCHAR tmp[128];
                            ULONG got = 0u, other = 0u;
                            Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);
                            NTSTATUS dst_st = HfiWaitForPacket(core, csr, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, 300u, tmp, sizeof(tmp), &got, &other);
                            if (dst_st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
                                core->HwWedged = TRUE;
                            }
                        }
                        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
                    }
                }
                core->ActiveOfeHandle = 0u;
            }
            if (core->HwWedged || core->UnsafeToTeardown ||
                gCores[0].HwWedged || gCores[1].HwWedged ||
                gCores[0].UnsafeToTeardown || gCores[1].UnsafeToTeardown) {
                /* NEVER call SET_REMOTE_STATE, PAS_SHUTDOWN, or DadaIspIcpBusRelease() when any core is wedged:
                 * shared ICP/CAMNOC_NRT AXI transactions could deadlock NOC and trigger SoC WDT reset. */
                core->Booted = FALSE;
                core->SysInitDone = FALSE;
                core->UbwcCfgDone = FALSE;
                core->RemoteStateSet = FALSE;
                core->ActiveOfeHandle = 0u;
                core->ActiveIpeHandle = 0u;
                core->State.Booted = 0u;
                if (core->HwWedged && NT_SUCCESS(overall)) overall = STATUS_DEVICE_HARDWARE_ERROR;
            } else {
                if (core->RemoteStateSet) {
                    (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
                    core->RemoteStateSet = FALSE;
                }
                NTSTATUS st = ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, &core->State);
                if (!NT_SUCCESS(st) && NT_SUCCESS(overall)) overall = st;
                if (NT_SUCCESS(st)) {
                    core->Booted = FALSE;
                    core->SysInitDone = FALSE;
                    core->UbwcCfgDone = FALSE;
                    core->HwWedged = FALSE;
                    core->ActiveOfeHandle = 0u;
                    core->ActiveIpeHandle = 0u;
                    core->State.Booted = 0u;
                    DadaIspIcpBusRelease();
                } else {
                    core->HwWedged = TRUE;
                }
            }
        }
        if (gHfiLocks[i] != NULL) WdfWaitLockRelease(gHfiLocks[i]);
    }
    reply->Core[0] = gCores[0].State;
    reply->Core[1] = gCores[1].State;
    reply->OverallStatus = overall;
    return overall;
}

NTSTATUS DadaIspShutdownIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (gStream.Active) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        RtlZeroMemory(reply, sizeof(*reply));
        reply->Size = sizeof(*reply);
        reply->Abi = DADA_ISP_ABI_VERSION;
        reply->OverallStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }
    if (InterlockedCompareExchange(&gIspBusy, 1, 0) != 0) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        RtlZeroMemory(reply, sizeof(*reply));
        reply->Size = sizeof(*reply);
        reply->Abi = DADA_ISP_ABI_VERSION;
        reply->OverallStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }
    if (gWarmIcpTimer != NULL) {
        (VOID)WdfTimerStop(gWarmIcpTimer, FALSE);
    }
    const BOOLEAN was_warm_bus = gWarmIcpBusHeld;
    gWarmIcpHeld = FALSE;
    gWarmIcpBusHeld = FALSE;
    NTSTATUS overall = ShutdownIcpInternal(core_mask, reply);
    if (was_warm_bus && !gCores[0].Booted && !gCores[1].Booted &&
        !gCores[0].HwWedged && !gCores[1].HwWedged) {
        DadaIspIcpBusRelease();
        ReleaseIspHrTimerLocked();
    }
    InterlockedExchange(&gIspBusy, 0);
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    return overall;
}

/* ---- Multi-Lens Safe CCI / GENI I2C Sensor Probe (delegated to sensor_bus.c) ---- */
NTSTATUS DadaIspProbeSensor(_In_ const DADA_ISP_SENSOR_REQ *req, _Out_ DADA_ISP_SENSOR_REPLY *reply) {
    /* Copy req before zeroing reply because METHOD_BUFFERED aliases input & output buffers */
    const DADA_ISP_SENSOR_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->SensorIndex = in_req.SensorIndex;

    if (in_req.SensorIndex >= DADA_ISP_SENSOR_MAX_COUNT) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    return DadaSensorBusProbeLens(in_req.SensorIndex, reply);
}

/* ---- Live RAW10 Front-End Capture: OVX9100 -> CSIPHY3 -> CSID0 -> MC_TFE0 WM23 ---- */
static NTSTATUS WriteKernelFile(const WCHAR *nt_path, const UCHAR *buf, ULONG size) {
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, nt_path);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb = {0};
    NTSTATUS st = ZwCreateFile(&h, FILE_WRITE_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, 0, FILE_OVERWRITE_IF,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH, NULL, 0);
    if (!NT_SUCCESS(st)) return st;
    LARGE_INTEGER off = {0};
    st = ZwWriteFile(h, NULL, NULL, NULL, &iosb, (PVOID)buf, size, &off, NULL);
    ZwClose(h);
    return (NT_SUCCESS(st) && iosb.Information == size) ? STATUS_SUCCESS : (NT_SUCCESS(st) ? STATUS_IO_DEVICE_ERROR : st);
}

static VOID TraceAppendStr(CHAR *buf, ULONG cap, ULONG *pos, const CHAR *s) {
    if (!s) s = "?";
    while (*s && (*pos + 1u) < cap) buf[(*pos)++] = *s++;
}

static VOID TraceAppendHex32(CHAR *buf, ULONG cap, ULONG *pos, ULONG v) {
    static const CHAR hex[] = "0123456789abcdef";
    for (int sh = 28; sh >= 0 && (*pos + 1u) < cap; sh -= 4) {
        buf[(*pos)++] = hex[(v >> sh) & 0xFu];
    }
}

static VOID PersistNrtDiagTrace(const CHAR *tag, ULONG extra0, ULONG extra1) {
    ISP_CAMNOC_NRT_DIAG d;
    RtlZeroMemory(&d, sizeof(d));
    CamnocNrtReadDiag(&d);
    ULONG qtb = 0u, hf = 0u;
    if (gTopPower.Gcc) {
        qtb = Rd32(gTopPower.Gcc, 0x7D014u);
        hf  = Rd32(gTopPower.Gcc, 0x7D018u);
    }
    CHAR buf[256];
    ULONG pos = 0u;
    const ULONG cap = sizeof(buf);
    TraceAppendStr(buf, cap, &pos, tag);
    TraceAppendStr(buf, cap, &pos, " st="); TraceAppendHex32(buf, cap, &pos, extra0);
    TraceAppendStr(buf, cap, &pos, " x=");  TraceAppendHex32(buf, cap, &pos, extra1);
    TraceAppendStr(buf, cap, &pos, " nrt="); TraceAppendHex32(buf, cap, &pos, d.Valid ? 1u : 0u);
    TraceAppendStr(buf, cap, &pos, " err="); TraceAppendHex32(buf, cap, &pos, d.ErrVld);
    TraceAppendStr(buf, cap, &pos, " e0=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[0]);
    TraceAppendStr(buf, cap, &pos, " e1=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[1]);
    TraceAppendStr(buf, cap, &pos, " e2=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[2]);
    TraceAppendStr(buf, cap, &pos, " e3=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[3]);
    TraceAppendStr(buf, cap, &pos, " e4=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[4]);
    TraceAppendStr(buf, cap, &pos, " e5=");  TraceAppendHex32(buf, cap, &pos, d.ErrLog[5]);
    TraceAppendStr(buf, cap, &pos, " qtb="); TraceAppendHex32(buf, cap, &pos, qtb);
    TraceAppendStr(buf, cap, &pos, " hf=");  TraceAppendHex32(buf, cap, &pos, hf);
    TraceAppendStr(buf, cap, &pos, "\r\n");
    if (pos > 0u) {
        (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\nrt_diag_last.txt",
                              (const UCHAR *)buf, pos);
    }
}

/* ---- Live Multi-Lens RAW10 Capture (delegated to sensor_bus.c) ---- */
NTSTATUS DadaIspCaptureRaw(_In_ const DADA_ISP_CAPTURE_REQ *req, _Out_ DADA_ISP_CAPTURE_REPLY *reply) {
    const DADA_ISP_CAPTURE_REQ in_req = *req;
    const ULONG lens_id = (in_req.Flags >> 24) & 0xFu;

    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (lens_id >= DADA_ISP_SENSOR_MAX_COUNT) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    if (!AcquireDiagnosticBusyLock()) {
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    NTSTATUS status = DadaSensorBusCaptureSingleFrame(lens_id, &in_req, reply);
    InterlockedExchange(&gIspBusy, 0);
    return status;
}

/* ---- M3 Actuator (VCM + OIS), Flash, and 3A Control IOCTLs ---- */
static VOID FillActuatorReplyFromVcm(DADA_ISP_ACTUATOR_REPLY *reply, ULONG op, const DADA_VCM_STATUS *v) {
    reply->LensId = v->LensId;
    reply->Op = op;
    reply->NtStatus = v->NtStatus;
    reply->Model = v->Model;
    reply->Supported = v->Supported;
    reply->Initialized = v->Initialized;
    reply->CurrentVal = v->CurrentDac;
    reply->MinVal = v->MinDac;
    reply->MaxVal = v->MaxDac;
    reply->SlaveAddress7Bit = v->SlaveAddress7Bit;
    reply->CciVersion = v->CciVersion;
    reply->CciIrq = v->CciIrq;
}

static VOID FillActuatorReplyFromOis(DADA_ISP_ACTUATOR_REPLY *reply, ULONG op, const DADA_OIS_STATUS *o) {
    reply->LensId = o->LensId;
    reply->Op = op;
    reply->NtStatus = o->NtStatus;
    reply->Model = o->Model;
    reply->Supported = o->Supported;
    reply->Initialized = (o->Mode != DADA_OIS_MODE_OFF) ? 1u : 0u;
    reply->CurrentVal = o->Mode;
    reply->AppsDirect = o->AppsDirect;
    reply->SscApoisManaged = o->SscApoisManaged;
    reply->FwFoundMask = o->FwFoundMask;
    reply->FwLoaded = o->FwLoaded;
    reply->FallbackActive = o->FallbackActive;
    reply->SlaveAddress7Bit = o->SlaveAddress7Bit;
    reply->Reserved[0] = o->Reserved[0];
    reply->Reserved[1] = o->Reserved[1];
    reply->Reserved[2] = o->Reserved[2];
    reply->CciVersion = o->CciVersion;
    reply->CciIrq = o->CciIrq;
    reply->ProgBytes = o->ProgBytes;
    reply->CoeffBytes = o->CoeffBytes;
    reply->MemBytes = o->MemBytes;
}

NTSTATUS DadaIspActuator(_In_ const DADA_ISP_ACTUATOR_REQ *req, _Out_ DADA_ISP_ACTUATOR_REPLY *reply) {
    const DADA_ISP_ACTUATOR_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->LensId = in_req.LensId;
    reply->Op = in_req.Op;

    if (in_req.LensId >= DADA_LENS_COUNT) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    DADA_VCM_STATUS vcm_st;
    DADA_OIS_STATUS ois_st;
    NTSTATUS status = STATUS_SUCCESS;

    switch (in_req.Op) {
        case DADA_ISP_ACTUATOR_OP_VCM_INIT:
            status = DadaVcmProbeAndInit(in_req.LensId, &vcm_st);
            FillActuatorReplyFromVcm(reply, in_req.Op, &vcm_st);
            break;
        case DADA_ISP_ACTUATOR_OP_VCM_SET:
            status = DadaVcmSetPosition(in_req.LensId, in_req.Value, &vcm_st);
            FillActuatorReplyFromVcm(reply, in_req.Op, &vcm_st);
            break;
        case DADA_ISP_ACTUATOR_OP_VCM_PARK:
            status = DadaVcmParkAndStandby(in_req.LensId);
            DadaVcmGetStatus(in_req.LensId, &vcm_st);
            vcm_st.NtStatus = status;
            FillActuatorReplyFromVcm(reply, in_req.Op, &vcm_st);
            break;
        case DADA_ISP_ACTUATOR_OP_VCM_STATUS:
            DadaVcmGetStatus(in_req.LensId, &vcm_st);
            status = vcm_st.NtStatus;
            FillActuatorReplyFromVcm(reply, in_req.Op, &vcm_st);
            break;
        case DADA_ISP_ACTUATOR_OP_OIS_INIT:
            status = DadaOisInit(in_req.LensId, (in_req.Flags & DADA_ISP_ACTUATOR_FLAG_LOAD_FW) != 0u, &ois_st);
            FillActuatorReplyFromOis(reply, in_req.Op, &ois_st);
            break;
        case DADA_ISP_ACTUATOR_OP_OIS_SET_MODE:
            status = DadaOisSetMode(in_req.LensId, in_req.Value, &ois_st);
            FillActuatorReplyFromOis(reply, in_req.Op, &ois_st);
            break;
        case DADA_ISP_ACTUATOR_OP_OIS_SHUTDOWN:
            status = DadaOisShutdown(in_req.LensId);
            DadaOisGetStatus(in_req.LensId, &ois_st);
            ois_st.NtStatus = status;
            FillActuatorReplyFromOis(reply, in_req.Op, &ois_st);
            break;
        case DADA_ISP_ACTUATOR_OP_OIS_STATUS:
            DadaOisGetStatus(in_req.LensId, &ois_st);
            status = ois_st.NtStatus;
            FillActuatorReplyFromOis(reply, in_req.Op, &ois_st);
            break;
        default:
            status = STATUS_INVALID_PARAMETER;
            reply->NtStatus = status;
            break;
    }

    reply->NtStatus = status;
    return status;
}

NTSTATUS DadaIspFlash(_In_ const DADA_ISP_FLASH_REQ *req, _Out_ DADA_ISP_FLASH_REPLY *reply) {
    const DADA_ISP_FLASH_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    DADA_FLASH_STATUS fs;
    RtlZeroMemory(&fs, sizeof(fs));
    NTSTATUS status = STATUS_SUCCESS;

    if (in_req.Mode == DADA_ISP_FLASH_OP_STATUS) {
        status = DadaFlashGetStatus(&fs);
    } else if (in_req.Mode == DADA_ISP_FLASH_OP_OFF) {
        status = DadaFlashForceOff();
        (VOID)DadaFlashGetStatus(&fs);
        if (!NT_SUCCESS(status)) fs.NtStatus = status;
    } else if (in_req.Mode == DADA_ISP_FLASH_OP_TORCH || in_req.Mode == DADA_ISP_FLASH_OP_FLASH) {
        DADA_FLASH_REQ freq;
        freq.Mode = (in_req.Mode == DADA_ISP_FLASH_OP_FLASH) ? DADA_FLASH_MODE_FLASH : DADA_FLASH_MODE_TORCH;
        freq.ChannelMask = in_req.ChannelMask;
        freq.CurrentMa = in_req.CurrentMa;
        freq.DurationMs = in_req.DurationMs;
        status = DadaFlashSet(&freq, &fs);
    } else {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    reply->NtStatus = status;
    reply->Initialized = fs.Initialized;
    reply->OwnershipOk = fs.OwnershipOk;
    reply->SpmiOwner = fs.SpmiOwner;
    reply->SpmiVersion = fs.SpmiVersion;
    reply->Apid = fs.Apid;
    reply->PeriphType = fs.PeriphType;
    reply->PeriphSubtype = fs.PeriphSubtype;
    reply->Status1 = fs.Status1;
    reply->Status2 = fs.Status2;
    reply->Status3 = fs.Status3;
    reply->ActiveMask = fs.ActiveMask;
    reply->SafetyClamped = fs.SafetyClamped;
    reply->Mode = fs.Mode;
    for (ULONG i = 0; i < DADA_FLASH_MAX_CHANNELS; i++) {
        reply->AppliedCurrentMa[i] = fs.AppliedCurrentMa[i];
        reply->AppliedDurationMs[i] = fs.AppliedDurationMs[i];
    }
    return status;
}

NTSTATUS DadaIsp3aCtrl(_In_ const DADA_ISP_3A_REQ *req, _Out_ DADA_ISP_3A_REPLY *reply) {
    const DADA_ISP_3A_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->LensId = in_req.LensId;

    if (in_req.LensId >= DADA_LENS_COUNT) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);

    if (!gPending3aSet[in_req.LensId]) {
        DADA_3A_LENS_CAPS caps;
        uint32_t d65_r = DADA_3A_Q8_ONE, d65_g = DADA_3A_Q8_ONE, d65_b = DADA_3A_Q8_ONE;
        RtlZeroMemory(&caps, sizeof(caps));
        (VOID)Dada3aGetDefaultLensCaps(in_req.LensId, &caps);
        (VOID)Dada3aGetDefaultD65Gains(in_req.LensId, &d65_r, &d65_g, &d65_b);
        gPending3a[in_req.LensId].ae_mode = DADA_3A_MODE_AUTO;
        gPending3a[in_req.LensId].awb_mode = DADA_3A_MODE_AUTO;
        gPending3a[in_req.LensId].af_mode = caps.has_af ? DADA_3A_MODE_AUTO : DADA_3A_MODE_OFF;
        gPending3a[in_req.LensId].manual_exp_lines = caps.exp_lines_default;
        gPending3a[in_req.LensId].manual_gain_q8 = caps.gain_q8_default;
        gPending3a[in_req.LensId].manual_gain_r_q8 = d65_r;
        gPending3a[in_req.LensId].manual_gain_g_q8 = d65_g;
        gPending3a[in_req.LensId].manual_gain_b_q8 = d65_b;
        gPending3a[in_req.LensId].manual_vcm_dac = caps.vcm_dac_inf;
        gPending3a[in_req.LensId].af_trigger = 0u;
        gPending3aSet[in_req.LensId] = TRUE;
    }

    DADA_3A_MANUAL_CTRL ctrl = gPending3a[in_req.LensId];
    const BOOLEAN active_match = (gStream.Active && !gStream.Closing && gStream.LensId == in_req.LensId);
    NTSTATUS status = STATUS_SUCCESS;

    if (in_req.Op == DADA_ISP_3A_OP_SET_CTRL) {
        const ULONG mask = ((ULONG)in_req.Flags & (DADA_ISP_3A_FLAG_SET_AE | DADA_ISP_3A_FLAG_SET_AWB | DADA_ISP_3A_FLAG_SET_AF));
        const BOOLEAN set_ae  = (mask == 0u) || ((mask & DADA_ISP_3A_FLAG_SET_AE) != 0u);
        const BOOLEAN set_awb = (mask == 0u) || ((mask & DADA_ISP_3A_FLAG_SET_AWB) != 0u);
        const BOOLEAN set_af  = (mask == 0u) || ((mask & DADA_ISP_3A_FLAG_SET_AF) != 0u);
        if (set_ae) {
            ctrl.ae_mode = in_req.AeMode;
            ctrl.manual_exp_lines = in_req.ManualExpLines;
            ctrl.manual_gain_q8 = in_req.ManualGainQ8;
        }
        if (set_awb) {
            ctrl.awb_mode = in_req.AwbMode;
            ctrl.manual_gain_r_q8 = in_req.ManualGainRQ8;
            ctrl.manual_gain_g_q8 = in_req.ManualGainGQ8;
            ctrl.manual_gain_b_q8 = in_req.ManualGainBQ8;
        }
        if (set_af) {
            ctrl.af_mode = in_req.AfMode;
            ctrl.manual_vcm_dac = in_req.ManualVcmDac;
            ctrl.af_trigger = in_req.AfTrigger;
        }
        gPending3a[in_req.LensId] = ctrl;
        gPending3aGen[in_req.LensId]++;
        if (active_match && gStream.Ctx3a.initialized) {
            (VOID)Dada3aSetManual(&gStream.Ctx3a, &ctrl);
            gPending3a[in_req.LensId].af_trigger = 0u;
            gStream.Applied3aGen = gPending3aGen[in_req.LensId];
            gStream.AeHoldoffFrames = 0u; /* Allow immediate manual AE/AF response */
            gStream.AfHoldoffFrames = 0u;
        }
    } else if (in_req.Op == DADA_ISP_3A_OP_TRIGGER_AF) {
        ctrl.af_trigger = 1u;
        gPending3a[in_req.LensId] = ctrl;
        gPending3aGen[in_req.LensId]++;
        if (active_match && gStream.Ctx3a.initialized) {
            (VOID)Dada3aTriggerAf(&gStream.Ctx3a);
            gPending3a[in_req.LensId].af_trigger = 0u;
            gStream.Applied3aGen = gPending3aGen[in_req.LensId];
        }
    } else if (in_req.Op != DADA_ISP_3A_OP_GET_STATUS) {
        status = STATUS_INVALID_PARAMETER;
    }

    if (active_match && gStream.Ctx3a.initialized) {
        reply->AeMode = gStream.Ctx3a.manual.ae_mode;
        reply->AwbMode = gStream.Ctx3a.manual.awb_mode;
        reply->AfMode = gStream.Ctx3a.manual.af_mode;
        reply->ExpLines = gStream.Ctx3a.out.exp_lines;
        reply->GainQ8 = gStream.Ctx3a.out.gain_q8;
        reply->GainRQ8 = gStream.Ctx3a.out.gain_r_q8;
        reply->GainGQ8 = gStream.Ctx3a.out.gain_g_q8;
        reply->GainBQ8 = gStream.Ctx3a.out.gain_b_q8;
        reply->VcmDac = gStream.Ctx3a.out.vcm_dac;
        reply->AfState = gStream.Ctx3a.out.af_state;
        reply->AfBestDac = gStream.Ctx3a.out.af_best_dac;
        reply->AeConverged = gStream.Ctx3a.out.ae_converged;
        reply->AwbConverged = gStream.Ctx3a.out.awb_converged;
        reply->AfConverged = gStream.Ctx3a.out.af_converged;
        reply->FrameCount = gStream.Ctx3a.out.frame_count;
        {
            uint32_t tel_luma = 0u;
            uint64_t tel_sharp = 0ULL;
            Dada3aGetLastTelemetry(&gStream.Ctx3a, &tel_luma, &tel_sharp);
            reply->MeanLumaQ8 = (ULONG)tel_luma;
            reply->Sharpness = (ULONGLONG)tel_sharp;
        }
    } else {
        const ISP_LAST_3A_STATE *last = &gLast3aState[in_req.LensId];
        reply->AeMode = ctrl.ae_mode;
        reply->AwbMode = ctrl.awb_mode;
        reply->AfMode = ctrl.af_mode;
        reply->ExpLines = (ctrl.ae_mode == DADA_3A_MODE_AUTO && last->Valid && last->ExpLines) ? last->ExpLines : ctrl.manual_exp_lines;
        reply->GainQ8 = (ctrl.ae_mode == DADA_3A_MODE_AUTO && last->Valid && last->GainQ8) ? last->GainQ8 : ctrl.manual_gain_q8;
        reply->GainRQ8 = (ctrl.awb_mode == DADA_3A_MODE_AUTO && last->Valid && last->GainRQ8) ? last->GainRQ8 : ctrl.manual_gain_r_q8;
        reply->GainGQ8 = (ctrl.awb_mode == DADA_3A_MODE_AUTO && last->Valid && last->GainGQ8) ? last->GainGQ8 : ctrl.manual_gain_g_q8;
        reply->GainBQ8 = (ctrl.awb_mode == DADA_3A_MODE_AUTO && last->Valid && last->GainBQ8) ? last->GainBQ8 : ctrl.manual_gain_b_q8;
        reply->VcmDac = (ctrl.af_mode == DADA_3A_MODE_AUTO && last->Valid && last->VcmDac) ? last->VcmDac : ctrl.manual_vcm_dac;
        reply->AfState = DADA_AF_STATE_IDLE;
        reply->MeanLumaQ8 = gLast3aLumaQ8[in_req.LensId];
        reply->Sharpness = gLast3aSharpness[in_req.LensId];
    }

    if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    reply->NtStatus = status;
    return status;
}

/* ---- M4 Streaming Session Engine (0x96C..0x96E) ---- */
static VOID StreamCacheClean(_In_opt_ PVOID va, _In_ ULONG bytes) {
    if (!va || bytes == 0u) return;
#if defined(__aarch64__) || defined(_M_ARM64)
    ULONG_PTR p = (ULONG_PTR)va & ~(ULONG_PTR)63u;
    const ULONG_PTR end = (ULONG_PTR)va + (ULONG_PTR)bytes;
    while (p < end) {
        __asm__ __volatile__("dc cvac, %0" : : "r"(p) : "memory");
        p += 64u;
    }
    __asm__ __volatile__("dsb sy" : : : "memory");
#else
    KeMemoryBarrier();
#endif
}

static VOID StreamCacheCleanInvalidate(_In_opt_ PVOID va, _In_ ULONG bytes) {
    if (!va || bytes == 0u) return;
#if defined(__aarch64__) || defined(_M_ARM64)
    ULONG_PTR p = (ULONG_PTR)va & ~(ULONG_PTR)63u;
    const ULONG_PTR end = (ULONG_PTR)va + (ULONG_PTR)bytes;
    while (p < end) {
        __asm__ __volatile__("dc civac, %0" : : "r"(p) : "memory");
        p += 64u;
    }
    __asm__ __volatile__("dsb sy" : : : "memory");
#else
    KeMemoryBarrier();
#endif
}

static NTSTATUS StreamOfeOpenAndConfig(ULONG width, ULONG height, ULONG bayer_order,
                                       _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a, ULONG timeout_ms,
                                       _Out_opt_ ULONG *out_cdm_bytes) {
    if (out_cdm_bytes) *out_cdm_bytes = 0u;
    ISP_CORE_RUNTIME *core1 = &gCores[1];
    if (core1->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core1->Booted || !core1->SharedVa) return STATUS_DEVICE_NOT_READY;
    PUCHAR csr1 = MapMmio(core1->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr1) return STATUS_INSUFFICIENT_RESOURCES;

    if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS st = EnsureCoreHfiReady(core1, csr1, timeout_ms, NULL);
    if (st == STATUS_IO_TIMEOUT) {
        core1->HwWedged = TRUE;
    }
    if (NT_SUCCESS(st) && core1->ActiveOfeHandle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_OFE_CREATE_HANDLE, DADA_HFI_OFE_HANDLE_TYPE_NRT,
                                 0x4441444153545231ULL, 1ULL);
        if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            st = STATUS_IO_DEVICE_ERROR;
        } else {
            Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
            st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
            if (NT_SUCCESS(st)) {
                if (got < sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK)) st = STATUS_DATA_ERROR;
                else {
                    const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
                    if (ch_ack->error_type != 0u || ch_ack->handle == 0u) st = STATUS_DEVICE_HARDWARE_ERROR;
                    else {
                        core1->ActiveOfeHandle = ch_ack->handle;
                        core1->ActiveOfeHandleType = DADA_HFI_OFE_HANDLE_TYPE_NRT;
                    }
                }
            } else if (st == STATUS_IO_TIMEOUT) {
                core1->HwWedged = TRUE;
            }
        }
    }
    if (NT_SUCCESS(st)) {
        UCHAR *shmem1 = core1->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
        const ULONG shmem1_iova = core1->HfiLayout.shared_mem_iova;
        DADA_OFE_CONFIG_IO *cfg_va = (DADA_OFE_CONFIG_IO *)(shmem1 + DADA_OFE_SHMEM_CONFIG_IO_OFF);
        if (DadaHfiBuildOfeConfigIo(cfg_va, width, height,
                                    DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, bayer_order,
                                    DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12,
                                    0x5354524F46453031ULL) != 0) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            UCHAR *slout1 = shmem1 + DADA_OFE_SHMEM_SLOUT_OFF;
            UCHAR *ofe_iq1 = shmem1 + DADA_OFE_SHMEM_IQ_OFF;
            const ULONG ofe_iq1_iova = shmem1_iova + DADA_OFE_SHMEM_IQ_OFF;
            uint32_t str_cdm_arr = 0u, str_cdm_tot = 0u;
            if (DadaHfiBuildOfeSlout(slout1, DADA_OFE_SHMEM_SLOUT_BYTES, width, height,
                                     DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) != 0 ||
                DadaHfiBuildOfeIqSettings(ofe_iq1, DADA_OFE_SHMEM_AUX_BYTES,
                                          DADA_OFE_FMT_MIPI_10, DADA_OFE_OUT_PORT_VIDEO_FULL,
                                          DADA_OFE_FMT_LINEAR_NV12) != 0 ||
                DadaHfiBuildOfeHostCdmWith3a(ofe_iq1 + DADA_OFE_HOST_CDM_IN_IQ_OFF, DADA_OFE_HOST_CDM_TOTAL_BYTES,
                                             ofe_iq1_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                                             DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12,
                                             iq3a, &str_cdm_arr, &str_cdm_tot) != 0) {
                st = STATUS_INVALID_PARAMETER;
            } else {
                gStream.OfeHostCdmArrBytes = str_cdm_arr;
                gStream.OfeHostCdmTotBytes = str_cdm_tot;
                KeMemoryBarrier();
                DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg_cmd;
                DadaHfiBuildDevAsyncIndirect(&cfg_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                             DADA_HFI_OFE_OPCODE_CONFIG_IO, core1->ActiveOfeHandle,
                                             shmem1_iova + DADA_OFE_SHMEM_CONFIG_IO_OFF,
                                             0x5354524346473031ULL, 1ULL);
                if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg_cmd, sizeof(cfg_cmd)) != 0) {
                    st = STATUS_IO_DEVICE_ERROR;
                } else {
                    Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
                    st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
                    if (NT_SUCCESS(st)) {
                        uint32_t cfg_err = 0u, rc = 0u, cdm_req = 0u;
                        if (DadaHfiParseOfeConfigIoAck(msg_buf, got, &cfg_err, &rc, &cdm_req) != 0) st = STATUS_DATA_ERROR;
                        else if (cfg_err != 0u || rc != 0u) st = STATUS_DEVICE_HARDWARE_ERROR;
                        else if (out_cdm_bytes) *out_cdm_bytes = cdm_req;
                    } else if (st == STATUS_IO_TIMEOUT) {
                        if (core1->ActiveOfeHandle != 0u) {
                            DADA_HFI_PKT_DEV_ASYNC_DESTROY ab_cmd;
                            UCHAR ab_buf[128];
                            ULONG ab_got = 0u, ab_other = 0u;
                            NTSTATUS ab_st = STATUS_IO_TIMEOUT;
                            DadaHfiBuildDevAsyncDestroy(&ab_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                                        DADA_HFI_OFE_OPCODE_ABORT, core1->ActiveOfeHandle,
                                                        0x5354524143463100ULL, 3ULL, 0x53414331ULL);
                            if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &ab_cmd, sizeof(ab_cmd)) == 0) {
                                Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
                                ab_st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, 300u,
                                                         ab_buf, sizeof(ab_buf), &ab_got, &ab_other);
                            }
                            if (!NT_SUCCESS(ab_st)) {
                                core1->HwWedged = TRUE;
                            }
                        } else {
                            core1->HwWedged = TRUE;
                        }
                    }
                }
            }
        }
    }
    if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
    MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamOfeSubmitFrame(ULONG frame_idx, ULONG width, ULONG height,
                                     ULONGLONG raw_pa, ULONGLONG nv12_pa,
                                     ULONGLONG cdm_pa, ULONG cdm_bytes,
                                     _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a) {
    ISP_CORE_RUNTIME *core1 = &gCores[1];
    if (core1->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core1->Booted || !core1->SharedVa || core1->ActiveOfeHandle == 0u) return STATUS_DEVICE_NOT_READY;
    if (!NT_SUCCESS(EnsureSmmuCameraConfigured())) return STATUS_DEVICE_CONFIGURATION_ERROR;
    PUCHAR csr1 = gStream.Icp1CsrVa;
    BOOLEAN csr1_local = FALSE;
    if (!csr1) {
        csr1 = MapMmio(core1->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (!csr1) return STATUS_INSUFFICIENT_RESOURCES;
        csr1_local = TRUE;
    }

    if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);
    UCHAR *shmem1 = core1->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
    const ULONG shmem1_iova = core1->HfiLayout.shared_mem_iova;
    const DADA_OFE_CONFIG_IO *cfg1 = (const DADA_OFE_CONFIG_IO *)(shmem1 + DADA_OFE_SHMEM_CONFIG_IO_OFF);
    const UCHAR *slout1 = shmem1 + DADA_OFE_SHMEM_SLOUT_OFF;
    UCHAR *ofe_iq1 = shmem1 + DADA_OFE_SHMEM_IQ_OFF;
    const ULONG ofe_iq1_iova = shmem1_iova + DADA_OFE_SHMEM_IQ_OFF;
    DADA_OFE_FRAME_PROCESS *fp1 = (DADA_OFE_FRAME_PROCESS *)(shmem1 + DADA_OFE_SHMEM_FRAME_PROC_OFF);
    const ULONG y_bytes = DadaHfiNv12DmaStride(width) * height;
    NTSTATUS st = STATUS_SUCCESS;

    /* Rebuild 21-pair OFE Host CDM per frame so hardware MAIN_COLOR_XFORM tracks live 3A WB + CCM */
    uint32_t dyn_cdm_arr = 0u, dyn_cdm_tot = 0u;
    if (DadaHfiBuildOfeHostCdmWith3a(ofe_iq1 + DADA_OFE_HOST_CDM_IN_IQ_OFF, DADA_OFE_HOST_CDM_TOTAL_BYTES,
                                     ofe_iq1_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                                     DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12,
                                     iq3a, &dyn_cdm_arr, &dyn_cdm_tot) == 0) {
        gStream.OfeHostCdmArrBytes = dyn_cdm_arr;
        gStream.OfeHostCdmTotBytes = dyn_cdm_tot;
    }
    const ULONG str_cdm_arr = gStream.OfeHostCdmArrBytes ? gStream.OfeHostCdmArrBytes : (ULONG)sizeof(DADA_HFI_CDM_PROGRAM_ARRAY);
    const ULONG str_cdm_tot = gStream.OfeHostCdmTotBytes ? gStream.OfeHostCdmTotBytes : (DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 21u * 8u);
    gStream.LastHwDiag = 0u;
    if (DadaHfiBuildOfeFrameProcess(fp1, (uint32_t)(frame_idx + 1u),
                                    DADA_OFE_IN_PORT_FE0, (ULONG)raw_pa,
                                    DADA_OFE_OUT_PORT_VIDEO_FULL, (ULONG)nv12_pa, (ULONG)(nv12_pa + y_bytes),
                                    shmem1_iova + DADA_OFE_SHMEM_SLOUT_OFF, DADA_OFE_SHMEM_SLOUT_BYTES,
                                    (ULONG)cdm_pa, cdm_bytes) != 0 ||
        DadaHfiSetOfeIqSettings(fp1, ofe_iq1_iova, DADA_OFE_IQ_SETTINGS_BYTES) != 0 ||
        DadaHfiSetOfeHostCdm(fp1, ofe_iq1_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                             str_cdm_arr, str_cdm_tot) != 0) {
        st = STATUS_INVALID_PARAMETER;
    } else {
        fp1->frame_op_mode = OfeOpModeForHandleType(core1->ActiveOfeHandleType);
        fp1->passes[0].pass_hdr[2] = 0u;
        if (DadaHfiValidateOfeFrame(cfg1, slout1, DADA_OFE_SHMEM_SLOUT_BYTES, fp1,
                                    DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) != 0) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            KeMemoryBarrier();
            DADA_HFI_PKT_DEV_ASYNC_INDIRECT fp_cmd;
            DadaHfiBuildDevAsyncIndirect(&fp_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                         DADA_HFI_OFE_OPCODE_FRAME_PROCESS, core1->ActiveOfeHandle,
                                         shmem1_iova + DADA_OFE_SHMEM_FRAME_PROC_OFF,
                                         0x5354524650310000ULL | (ULONGLONG)frame_idx, 1ULL);
            if (DadaHfiQueueWrite(core1->SharedVa, DADA_HFI_Q_CMD_INDEX, &fp_cmd, sizeof(fp_cmd)) != 0) {
                st = STATUS_IO_DEVICE_ERROR;
            } else {
                Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
            }
        }
    }
    if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
    if (csr1_local) MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamOfeWaitFrame(ULONG width, ULONG height, ULONGLONG raw_pa,
                                   ULONGLONG nv12_pa, ULONG timeout_ms) {
    ISP_CORE_RUNTIME *core1 = &gCores[1];
    if (core1->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core1->Booted || !core1->SharedVa || core1->ActiveOfeHandle == 0u) return STATUS_DEVICE_NOT_READY;
    PUCHAR csr1 = gStream.Icp1CsrVa;
    BOOLEAN csr1_local = FALSE;
    if (!csr1) {
        csr1 = MapMmio(core1->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (!csr1) return STATUS_INSUFFICIENT_RESOURCES;
        csr1_local = TRUE;
    }

    if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS st = HfiWaitForPacket(core1, csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (NT_SUCCESS(st)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *fack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        ULONG res = (got >= sizeof(*fack) + 4u) ? *(const ULONG *)(msg_buf + sizeof(*fack)) : 0u;
        if (got < sizeof(*fack)) {
            core1->HwWedged = TRUE;
            st = STATUS_DATA_ERROR;
        } else if (fack->error_type != 0u || res != 0u) {
            gStream.LastHwDiag = 0x10000000u | ((fack->error_type & 0xFFu) << 20u) | (res & 0xFFFFFu);
            DbgPrint("dada_isp: StreamOfeRunFrame err=%u res=0x%08x w=%u h=%u raw=0x%llx nv12=0x%llx\n",
                     fack->error_type, res, width, height, raw_pa, nv12_pa);
            if (HfiFrameErrWedgesHw(fack->error_type, res)) {
                core1->HwWedged = TRUE;
            }
            st = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else if (st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
        gStream.LastHwDiag = 0x1F000000u | (other & 0x00FFFFFFu);
        core1->HwWedged = TRUE;
    }
    if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
    if (csr1_local) MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamOfeRunFrame(ULONG frame_idx, ULONG width, ULONG height,
                                  ULONGLONG raw_pa, ULONGLONG nv12_pa,
                                  ULONGLONG cdm_pa, ULONG cdm_bytes,
                                  _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a, ULONG timeout_ms) {
    NTSTATUS st = StreamOfeSubmitFrame(frame_idx, width, height, raw_pa, nv12_pa, cdm_pa, cdm_bytes, iq3a);
    if (!NT_SUCCESS(st)) return st;
    return StreamOfeWaitFrame(width, height, raw_pa, nv12_pa, timeout_ms);
}

static NTSTATUS StreamIpeOpenAndConfig(ULONG in_w, ULONG in_h, ULONG out_w, ULONG out_h,
                                       ULONG ref_flags,
                                       _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a, ULONG timeout_ms,
                                       _Out_opt_ ULONG *out_scratch_bytes,
                                       _Out_opt_ ULONG *out_cdm_bytes) {
    if (out_scratch_bytes) *out_scratch_bytes = 0u;
    if (out_cdm_bytes) *out_cdm_bytes = 0u;
    ISP_CORE_RUNTIME *core0 = &gCores[0];
    if (core0->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core0->Booted || !core0->SharedVa) return STATUS_DEVICE_NOT_READY;
    PUCHAR csr0 = gStream.Icp0CsrVa;
    BOOLEAN csr0_local = FALSE;
    if (!csr0) {
        csr0 = MapMmio(core0->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (!csr0) return STATUS_INSUFFICIENT_RESOURCES;
        csr0_local = TRUE;
    }

    if (gHfiLocks[0] != NULL) WdfWaitLockAcquire(gHfiLocks[0], NULL);
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS st = EnsureCoreHfiReady(core0, csr0, timeout_ms, NULL);
    if (st == STATUS_IO_TIMEOUT) {
        core0->HwWedged = TRUE;
    }
    if (NT_SUCCESS(st) && core0->ActiveIpeHandle == 0u) {
        DADA_HFI_PKT_CREATE_HANDLE ch_cmd;
        DadaHfiBuildCreateHandle(&ch_cmd, DADA_HFI_CMD_IPEBPS_CREATE_HANDLE, DADA_HFI_HANDLE_TYPE_NRT,
                                 0x5354524950453031ULL, 1ULL);
        if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &ch_cmd, sizeof(ch_cmd)) != 0) {
            st = STATUS_IO_DEVICE_ERROR;
        } else {
            Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
            st = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
            if (NT_SUCCESS(st)) {
                const DADA_HFI_PKT_CREATE_HANDLE_ACK *ch_ack = (const DADA_HFI_PKT_CREATE_HANDLE_ACK *)msg_buf;
                if (got < sizeof(*ch_ack)) st = STATUS_DATA_ERROR;
                else if (ch_ack->error_type != 0u || ch_ack->handle == 0u) st = STATUS_DEVICE_HARDWARE_ERROR;
                else core0->ActiveIpeHandle = ch_ack->handle;
            } else if (st == STATUS_IO_TIMEOUT) {
                core0->HwWedged = TRUE;
            }
        }
    }
    if (NT_SUCCESS(st)) {
        UCHAR *shmem0 = core0->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
        const ULONG shmem0_iova = core0->HfiLayout.shared_mem_iova;
        DADA_IPE_CONFIG_IO *cfg0 = (DADA_IPE_CONFIG_IO *)(shmem0 + DADA_IPE_SHMEM_CONFIG_IO_OFF);
        UCHAR *slout0 = shmem0 + DADA_IPE_SHMEM_SLOUT_OFF;
        UCHAR *iq0 = shmem0 + DADA_IPE_SHMEM_IQ_OFF;
        RtlZeroMemory(iq0, DADA_IPE_SHMEM_IQ_BYTES);
        if (DadaHfiBuildIpeIqSettingsWith3a(iq0, DADA_IPE_SHMEM_IQ_BYTES, in_w, in_h, out_w, out_h, iq3a) != 0 ||
            DadaHfiBuildIpeConfigIoScaled(cfg0, in_w, in_h, out_w, out_h,
                                          DADA_IPE_IMG_OUT_DISPLAY, 0u, 0x5354524943463031ULL) != 0 ||
            (ref_flags != 0u &&
             DadaHfiConfigureIpeRefImages(cfg0, in_w, in_h, DADA_STREAM_IPE_REF_DS_FMT, ref_flags) != 0) ||
            DadaHfiBuildIpeSloutScaled(slout0, DADA_IPE_SHMEM_SLOUT_BYTES, in_w, in_h, out_w, out_h,
                                       DADA_IPE_STRIPE_PORT_DISP_OUT) != 0) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            cfg0->cmd_data.mux_mode = 0u;
            cfg0->cmd_data.topology_type = DADA_IPE_TOPOLOGY_DEFAULT;
            KeMemoryBarrier();
            DADA_HFI_PKT_DEV_ASYNC_INDIRECT cfg0_cmd;
            DadaHfiBuildDevAsyncIndirect(&cfg0_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                         DADA_HFI_IPE_OPCODE_CONFIG_IO, core0->ActiveIpeHandle,
                                         shmem0_iova + DADA_IPE_SHMEM_CONFIG_IO_OFF,
                                         0x5354524943463032ULL, 1ULL);
            if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &cfg0_cmd, sizeof(cfg0_cmd)) != 0) {
                st = STATUS_IO_DEVICE_ERROR;
            } else {
                Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
                st = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
                if (NT_SUCCESS(st)) {
                    uint32_t cfg_err = 0u, rc = 0u, scratch_req = 0u, cdm_req = 0u;
                    if (DadaHfiParseIpeConfigIoAck(msg_buf, got, &cfg_err, &rc, &scratch_req, &cdm_req) != 0) st = STATUS_DATA_ERROR;
                    else if (cfg_err != 0u || rc != 0u) st = STATUS_DEVICE_HARDWARE_ERROR;
                    else {
                        if (out_scratch_bytes) *out_scratch_bytes = scratch_req;
                        if (out_cdm_bytes) *out_cdm_bytes = cdm_req;
                    }
                } else if (st == STATUS_IO_TIMEOUT) {
                    if (core0->ActiveIpeHandle != 0u) {
                        DADA_HFI_PKT_DEV_ASYNC_DESTROY ab_cmd;
                        UCHAR ab_buf[128];
                        ULONG ab_got = 0u, ab_other = 0u;
                        NTSTATUS ab_st = STATUS_IO_TIMEOUT;
                        DadaHfiBuildDevAsyncDestroy(&ab_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                                    DADA_HFI_IPE_OPCODE_ABORT, core0->ActiveIpeHandle,
                                                    0x5354524941434630ULL, 3ULL, 0x53494330ULL);
                        if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &ab_cmd, sizeof(ab_cmd)) == 0) {
                            Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
                            ab_st = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK, 300u,
                                                     ab_buf, sizeof(ab_buf), &ab_got, &ab_other);
                        }
                        if (!NT_SUCCESS(ab_st)) {
                            core0->HwWedged = TRUE;
                        }
                    } else {
                        core0->HwWedged = TRUE;
                    }
                }
            }
        }
    }
    if (gHfiLocks[0] != NULL) WdfWaitLockRelease(gHfiLocks[0]);
    if (csr0_local) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamIpeSubmitFrame(ULONG frame_idx, ULONG in_w, ULONG in_h, ULONG out_w, ULONG out_h,
                                     ULONGLONG in_pa, ULONGLONG out_pa,
                                     ULONGLONG cdm_pa, ULONG cdm_bytes, ULONGLONG scratch_pa,
                                     _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a) {
    ISP_CORE_RUNTIME *core0 = &gCores[0];
    if (core0->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core0->Booted || !core0->SharedVa || core0->ActiveIpeHandle == 0u) return STATUS_DEVICE_NOT_READY;
    if (!NT_SUCCESS(EnsureSmmuCameraConfigured())) return STATUS_DEVICE_CONFIGURATION_ERROR;
    const ULONG in_y_bytes = DadaHfiNv12DmaStride(in_w) * in_h;
    const ULONG out_y_bytes = DadaHfiNv12DmaStride(out_w) * out_h;
    if (in_pa == 0ULL || out_pa == 0ULL || cdm_pa == 0ULL || scratch_pa == 0ULL ||
        ((in_pa | (in_pa + in_y_bytes) | out_pa | (out_pa + out_y_bytes) | cdm_pa | scratch_pa) & 0xFFULL) != 0ULL) {
        return STATUS_INVALID_PARAMETER;
    }
    PUCHAR csr0 = gStream.Icp0CsrVa;
    BOOLEAN csr0_local = FALSE;
    if (!csr0) {
        csr0 = MapMmio(core0->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (!csr0) return STATUS_INSUFFICIENT_RESOURCES;
        csr0_local = TRUE;
    }

    if (gHfiLocks[0] != NULL) WdfWaitLockAcquire(gHfiLocks[0], NULL);
    UCHAR *shmem0 = core0->SharedVa + DADA_HFI_SHARED_MEM_OFFSET;
    const ULONG shmem0_iova = core0->HfiLayout.shared_mem_iova;
    const DADA_IPE_CONFIG_IO *cfg0 = (const DADA_IPE_CONFIG_IO *)(shmem0 + DADA_IPE_SHMEM_CONFIG_IO_OFF);
    DADA_IPE_FRAME_PROCESS *fp0 = (DADA_IPE_FRAME_PROCESS *)(shmem0 + DADA_IPE_SHMEM_FRAME_PROC_OFF);
    UCHAR *iq0 = shmem0 + DADA_IPE_SHMEM_IQ_OFF;
    NTSTATUS st = STATUS_SUCCESS;
    uint32_t cx = 0u, cy = 0u, cw = in_w, ch = in_h;
    DadaHfiComputeAspectCrop(in_w, in_h, out_w, out_h, &cx, &cy, &cw, &ch);

    const ULONG stream_ref_mask = IpeOutRefMaskForFlags(gStream.IpeRefFlags) | IpeInRefMaskForFlags(gStream.IpeRefFlags);
    ULONG stream_ref_offs[8] = {0};
    ULONG stream_ref_total = 0u;
    if (stream_ref_mask != 0u) {
        ComputeIpeRefScratchLayout(in_w, in_h, DADA_STREAM_IPE_REF_DS_FMT, stream_ref_mask,
                                   stream_ref_offs, &stream_ref_total);
    }
    if (iq3a != NULL &&
        DadaHfiBuildIpeIqSettingsWith3a(iq0, DADA_IPE_SHMEM_IQ_BYTES, in_w, in_h, out_w, out_h, iq3a) != 0) {
        st = STATUS_INVALID_PARAMETER;
    } else if (DadaHfiBuildIpeFrameProcess(fp0, (uint32_t)(frame_idx + 1u),
                                    (ULONG)in_pa, (ULONG)(in_pa + in_y_bytes),
                                    DADA_IPE_IMG_OUT_DISPLAY, (ULONG)out_pa, (ULONG)(out_pa + out_y_bytes),
                                    shmem0_iova + DADA_IPE_SHMEM_SLOUT_OFF,
                                    shmem0_iova + DADA_IPE_SHMEM_IQ_OFF,
                                    (ULONG)cdm_pa, cdm_bytes,
                                    0x5354524946500000ULL | (ULONGLONG)frame_idx) != 0 ||
        DadaHfiSetIpeScratchBuffer(fp0, (ULONG)scratch_pa) != 0 ||
        (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF].format != 0u &&
         (gStream.RefDs64Pa == 0ULL || gStream.RefDs64AllocBytes < stream_ref_total ||
          DadaHfiSetIpeRefBuffers(fp0,
                                  (ULONG)(gStream.RefDs64Pa + stream_ref_offs[0]),
                                  (ULONG)(gStream.RefDs64Pa + stream_ref_offs[1]),
                                  (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                  (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_16].format != 0u)
                                      ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[4])
                                      : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                  (cfg0->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_64].format != 0u)
                                      ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[6])
                                      : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u) != 0)) ||
        (cfg0->cmd_data.images[DADA_IPE_IMG_IN_DS_4].format != 0u &&
         (gStream.RefDs64Pa == 0ULL || gStream.RefDs64AllocBytes < stream_ref_total ||
          DadaHfiSetIpeInDsBuffers(fp0,
                                   (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                   (cfg0->cmd_data.images[DADA_IPE_IMG_IN_DS_16].format != 0u)
                                       ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[4])
                                       : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                   (cfg0->cmd_data.images[DADA_IPE_IMG_IN_DS_64].format != 0u)
                                       ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[6])
                                       : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u) != 0)) ||
        (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF].format != 0u &&
         (gStream.RefDs64Pa == 0ULL || gStream.RefDs64AllocBytes < stream_ref_total ||
          DadaHfiSetIpeInRefBuffers(fp0,
                                    (ULONG)(gStream.RefDs64Pa + stream_ref_offs[0]),
                                    (ULONG)(gStream.RefDs64Pa + stream_ref_offs[1]),
                                    (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_16].format != 0u)
                                        ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[4])
                                        : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u,
                                    (cfg0->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_64].format != 0u)
                                        ? (ULONG)(gStream.RefDs64Pa + stream_ref_offs[6])
                                        : (ULONG)(gStream.RefDs64Pa + stream_ref_offs[2]), 0u) != 0)) ||
        DadaHfiSetIpeIcaGeo(fp0, in_w, in_h, cx, cy, cw, ch, out_w, out_h) != 0) {
        st = STATUS_INVALID_PARAMETER;
    } else {
        KeMemoryBarrier();
        DADA_HFI_PKT_DEV_ASYNC_INDIRECT fp0_cmd;
        DadaHfiBuildDevAsyncIndirect(&fp0_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                     DADA_HFI_IPE_OPCODE_FRAME_PROCESS, core0->ActiveIpeHandle,
                                     shmem0_iova + DADA_IPE_SHMEM_FRAME_PROC_OFF,
                                     0x5354524946510000ULL | (ULONGLONG)frame_idx, 1ULL);
        if (DadaHfiQueueWrite(core0->SharedVa, DADA_HFI_Q_CMD_INDEX, &fp0_cmd, sizeof(fp0_cmd)) != 0) {
            st = STATUS_IO_DEVICE_ERROR;
        } else {
            Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
        }
    }
    if (gHfiLocks[0] != NULL) WdfWaitLockRelease(gHfiLocks[0]);
    if (csr0_local) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamIpeWaitFrame(ULONG in_w, ULONG in_h, ULONG out_w, ULONG out_h, ULONG timeout_ms) {
    ISP_CORE_RUNTIME *core0 = &gCores[0];
    if (core0->HwWedged) return STATUS_DEVICE_HARDWARE_ERROR;
    if (!core0->Booted || !core0->SharedVa || core0->ActiveIpeHandle == 0u) return STATUS_DEVICE_NOT_READY;
    PUCHAR csr0 = gStream.Icp0CsrVa;
    BOOLEAN csr0_local = FALSE;
    if (!csr0) {
        csr0 = MapMmio(core0->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (!csr0) return STATUS_INSUFFICIENT_RESOURCES;
        csr0_local = TRUE;
    }

    if (gHfiLocks[0] != NULL) WdfWaitLockAcquire(gHfiLocks[0], NULL);
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    NTSTATUS st = HfiWaitForPacket(core0, csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK, timeout_ms, msg_buf, sizeof(msg_buf), &got, &other);
    if (NT_SUCCESS(st)) {
        const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *fack = (const DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)msg_buf;
        ULONG res = (got >= sizeof(*fack) + 4u) ? *(const ULONG *)(msg_buf + sizeof(*fack)) : 0u;
        if (got < sizeof(*fack)) {
            core0->HwWedged = TRUE;
            st = STATUS_DATA_ERROR;
        } else if (fack->error_type != 0u || res != 0u) {
            gStream.LastHwDiag = 0x20000000u | ((fack->error_type & 0xFFu) << 20u) | (res & 0xFFFFFu);
            DbgPrint("dada_isp: StreamIpeRunFrame err=%u res=0x%08x in=%ux%u out=%ux%u\n",
                     fack->error_type, res, in_w, in_h, out_w, out_h);
            if (HfiFrameErrWedgesHw(fack->error_type, res)) {
                core0->HwWedged = TRUE;
            }
            st = STATUS_DEVICE_HARDWARE_ERROR;
        }
    } else if (st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
        gStream.LastHwDiag = 0x2F000000u | (other & 0x00FFFFFFu);
        core0->HwWedged = TRUE;
    }
    if (gHfiLocks[0] != NULL) WdfWaitLockRelease(gHfiLocks[0]);
    if (csr0_local) MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
    return st;
}

static NTSTATUS StreamIpeRunFrame(ULONG frame_idx, ULONG in_w, ULONG in_h, ULONG out_w, ULONG out_h,
                                  ULONGLONG in_pa, ULONGLONG out_pa,
                                  ULONGLONG cdm_pa, ULONG cdm_bytes, ULONGLONG scratch_pa,
                                  _In_opt_ const DADA_HFI_IQ_3A_CFG *iq3a, ULONG timeout_ms) {
    NTSTATUS st = StreamIpeSubmitFrame(frame_idx, in_w, in_h, out_w, out_h, in_pa, out_pa, cdm_pa, cdm_bytes, scratch_pa, iq3a);
    if (!NT_SUCCESS(st)) return st;
    return StreamIpeWaitFrame(in_w, in_h, out_w, out_h, timeout_ms);
}

static VOID StreamDestroyIcpHandles(VOID) {
    UCHAR msg_buf[256];
    ULONG got = 0u, other = 0u;
    if (gCores[0].Booted && !gCores[0].HwWedged && gCores[0].SharedVa && gCores[0].ActiveIpeHandle != 0u) {
        PUCHAR csr0 = MapMmio(gCores[0].CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (csr0) {
            if (gHfiLocks[0] != NULL) WdfWaitLockAcquire(gHfiLocks[0], NULL);
            DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
            DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                        DADA_HFI_IPE_OPCODE_DESTROY, gCores[0].ActiveIpeHandle,
                                        0x5354524453543031ULL, 3ULL, 0x44535430ULL);
            if (DadaHfiQueueWrite(gCores[0].SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
                Wr32(csr0, ICP_CSR_HOST2ICPINT, 1u);
                NTSTATUS dst_st = HfiWaitForPacket(&gCores[0], csr0, DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK, 500u, msg_buf, sizeof(msg_buf), &got, &other);
                if (dst_st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
                    gCores[0].HwWedged = TRUE;
                }
            }
            gCores[0].ActiveIpeHandle = 0u;
            if (gHfiLocks[0] != NULL) WdfWaitLockRelease(gHfiLocks[0]);
            MmUnmapIoSpace(csr0, DADA_ICP0_CSR_SIZE);
        }
    }
    if (gCores[1].Booted && !gCores[1].HwWedged && gCores[1].SharedVa && gCores[1].ActiveOfeHandle != 0u) {
        PUCHAR csr1 = MapMmio(gCores[1].CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
        if (csr1) {
            if (gHfiLocks[1] != NULL) WdfWaitLockAcquire(gHfiLocks[1], NULL);
            SleepMs(10u);
            DADA_HFI_PKT_DEV_ASYNC_DESTROY dst_cmd;
            DadaHfiBuildDevAsyncDestroy(&dst_cmd, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                        DADA_HFI_OFE_OPCODE_DESTROY, gCores[1].ActiveOfeHandle,
                                        0x5354524453543131ULL, 3ULL, 0x44535431ULL);
            if (DadaHfiQueueWrite(gCores[1].SharedVa, DADA_HFI_Q_CMD_INDEX, &dst_cmd, sizeof(dst_cmd)) == 0) {
                Wr32(csr1, ICP_CSR_HOST2ICPINT, 1u);
                NTSTATUS dst_st = HfiWaitForPacket(&gCores[1], csr1, DADA_HFI_MSG_OFE_ASYNC_CMD_ACK, 500u, msg_buf, sizeof(msg_buf), &got, &other);
                if (dst_st == STATUS_IO_TIMEOUT || other == 0xDEAD0010u) {
                    gCores[1].HwWedged = TRUE;
                }
            }
            gCores[1].ActiveOfeHandle = 0u;
            if (gHfiLocks[1] != NULL) WdfWaitLockRelease(gHfiLocks[1]);
            MmUnmapIoSpace(csr1, DADA_ICP0_CSR_SIZE);
        }
    }
}

static VOID Nv12ResizeCopy(_In_reads_bytes_(src_stride * src_h * 3u / 2u) const UCHAR *src,
                           ULONG src_w, ULONG src_h, ULONG src_stride,
                           _Out_writes_bytes_(dst_stride * dst_h * 3u / 2u) UCHAR *dst,
                           ULONG dst_w, ULONG dst_h, ULONG dst_stride) {
    if (src_w == dst_w && src_h == dst_h && src_stride == dst_w && dst_stride == dst_w) {
        RtlCopyMemory(dst, src, (SIZE_T)dst_w * (SIZE_T)dst_h + ((SIZE_T)dst_w * (SIZE_T)dst_h) / 2u);
        return;
    }
    const UCHAR *src_y = src;
    const UCHAR *src_uv = src + (SIZE_T)src_stride * (SIZE_T)src_h;
    UCHAR *dst_y = dst;
    UCHAR *dst_uv = dst + (SIZE_T)dst_stride * (SIZE_T)dst_h;
    for (ULONG y = 0u; y < dst_h; y++) {
        const ULONG sy = (y * src_h) / dst_h;
        const UCHAR *srow = src_y + (SIZE_T)sy * (SIZE_T)src_stride;
        UCHAR *drow = dst_y + (SIZE_T)y * (SIZE_T)dst_stride;
        if (src_w == dst_w) {
            RtlCopyMemory(drow, srow, dst_w);
        } else {
            for (ULONG x = 0u; x < dst_w; x++) {
                drow[x] = srow[(x * src_w) / dst_w];
            }
        }
    }
    const ULONG dst_uv_h = dst_h / 2u;
    const ULONG src_uv_h = src_h / 2u;
    const ULONG dst_cw = dst_w / 2u;
    const ULONG src_cw = src_w / 2u;
    for (ULONG y = 0u; y < dst_uv_h; y++) {
        const ULONG sy = (y * src_uv_h) / dst_uv_h;
        const UCHAR *srow = src_uv + (SIZE_T)sy * (SIZE_T)src_stride;
        UCHAR *drow = dst_uv + (SIZE_T)y * (SIZE_T)dst_stride;
        if (src_w == dst_w) {
            RtlCopyMemory(drow, srow, dst_w);
        } else {
            for (ULONG cx = 0u; cx < dst_cw; cx++) {
                const ULONG sx = (cx * src_cw) / dst_cw;
                drow[cx * 2u + 0u] = srow[sx * 2u + 0u];
                drow[cx * 2u + 1u] = srow[sx * 2u + 1u];
            }
        }
    }
}

static VOID L8ResizeCopy(_In_reads_bytes_(src_stride * src_h) const UCHAR *src,
                         ULONG src_w, ULONG src_h, ULONG src_stride,
                         _Out_writes_bytes_(dst_stride * dst_h) UCHAR *dst,
                         ULONG dst_w, ULONG dst_h, ULONG dst_stride) {
    if (src_w == dst_w && src_h == dst_h && src_stride == dst_w && dst_stride == dst_w) {
        RtlCopyMemory(dst, src, dst_w * dst_h);
        return;
    }
    for (ULONG y = 0u; y < dst_h; y++) {
        const ULONG sy = (y * src_h) / dst_h;
        const UCHAR *srow = src + sy * src_stride;
        UCHAR *drow = dst + y * dst_stride;
        if (src_w == dst_w) {
            RtlCopyMemory(drow, srow, dst_w);
        } else {
            for (ULONG x = 0u; x < dst_w; x++) {
                drow[x] = srow[(x * src_w) / dst_w];
            }
        }
    }
}

static VOID GenerateSyntheticPattern(ULONG frame_idx, const DADA_3A_OUTPUT *a3,
                                     BOOLEAN is_raw10, PUCHAR dst,
                                     ULONG width, ULONG height, ULONG stride) {
    const ULONG gain_scale = a3 ? ((a3->exp_lines * a3->gain_q8) >> 8) : 600u;
    const ULONG phase = frame_idx * 3u;
    if (is_raw10) {
        for (ULONG y = 0u; y < height; y++) {
            PUCHAR row = dst + y * stride;
            const ULONG row_bytes = (width * 5u) / 4u;
            for (ULONG i = 0u; i < row_bytes; i++) {
                row[i] = (UCHAR)(((i + y + phase) & 0x7Fu) | 0x40u);
            }
        }
        return;
    }
    const UCHAR y_base = (UCHAR)(64u + ((gain_scale + phase) & 0x5Fu));
    const ULONG y_bytes = stride * height;
    for (ULONG y = 0u; y < height; y++) {
        PUCHAR row = dst + y * stride;
        const UCHAR band = (UCHAR)((y + phase) & 0x3Fu);
        const BOOLEAN in_box = (y >= height / 4u && y < (3u * height) / 4u);
        for (ULONG x = 0u; x < width; x++) {
            UCHAR v = (UCHAR)(y_base + ((band + ((x >> 3) & 0x1Fu)) & 0x3Fu));
            if (in_box && x >= width / 4u && x < (3u * width) / 4u && ((x ^ y) & 0x10u) != 0u) {
                v = (UCHAR)(v < 210u ? v + 32u : 242u);
            }
            row[x] = v;
        }
    }
    const ULONG uv_h = height / 2u;
    for (ULONG y = 0u; y < uv_h; y++) {
        PUCHAR row = dst + y_bytes + y * stride;
        for (ULONG x = 0u; x + 1u < width; x += 2u) {
            row[x + 0u] = (UCHAR)(0x78u + ((frame_idx + (x >> 5)) & 0x0Fu));
            row[x + 1u] = (UCHAR)(0x84u - ((frame_idx + (y >> 4)) & 0x0Fu));
        }
    }
}

static ULONG CoreMaskFromFlags(BOOLEAN need0, BOOLEAN need1) {
    if (need0 && need1) return DADA_ISP_CORE_BOTH;
    if (need0) return DADA_ISP_CORE_ICP0;
    if (need1) return DADA_ISP_CORE_ICP1;
    return DADA_ISP_CORE_BOTH;
}

typedef struct _STREAM_DMA_CACHE_SLOT {
    PUCHAR              Va;
    ULONGLONG           Pa;
    ULONG               AllocBytes;
    MEMORY_CACHING_TYPE Cache;
} STREAM_DMA_CACHE_SLOT;

#define STREAM_DMA_SLOT_MID_NV12    0u
#define STREAM_DMA_SLOT_OUT_NV12    1u
#define STREAM_DMA_SLOT_CDM         2u
#define STREAM_DMA_SLOT_REF_DS64    3u
#define STREAM_DMA_SLOT_RAW_SYNTH   4u
#define STREAM_DMA_SLOT_IPE_SCRATCH 5u
#define STREAM_DMA_SLOT_MID_NV12_B  6u
#define STREAM_DMA_SLOT_IPE_CDM     7u
#define STREAM_DMA_SLOT_OUT_NV12_B  8u
#define STREAM_DMA_SLOT_COUNT       9u

static STREAM_DMA_CACHE_SLOT gStreamDmaCache[STREAM_DMA_SLOT_COUNT] = {0};

static VOID StreamDmaCacheFreeSlot(ULONG idx) {
    if (idx >= STREAM_DMA_SLOT_COUNT) return;
    if (gStreamDmaCache[idx].Va != NULL) {
        if (gStreamDmaCache[idx].Cache == MmCached) {
            StreamCacheCleanInvalidate(gStreamDmaCache[idx].Va, gStreamDmaCache[idx].AllocBytes);
        }
        MmFreeContiguousMemorySpecifyCache(gStreamDmaCache[idx].Va,
                                            gStreamDmaCache[idx].AllocBytes,
                                            gStreamDmaCache[idx].Cache);
        RtlZeroMemory(&gStreamDmaCache[idx], sizeof(gStreamDmaCache[idx]));
    }
}

static VOID StreamDmaCacheFreeAll(VOID) {
    for (ULONG i = 0u; i < STREAM_DMA_SLOT_COUNT; i++) {
        StreamDmaCacheFreeSlot(i);
    }
    DadaSensorBusFreeDmaCache();
}

static NTSTATUS StreamDmaCacheAcquire(ULONG idx, ULONG bytes, MEMORY_CACHING_TYPE cache,
                                      BOOLEAN clean_cache, _Out_ PUCHAR *out_va,
                                      _Out_ ULONGLONG *out_pa, _Out_ ULONG *out_alloc_bytes) {
    *out_va = NULL;
    *out_pa = 0ULL;
    *out_alloc_bytes = 0u;
    if (idx >= STREAM_DMA_SLOT_COUNT || bytes == 0u) return STATUS_INVALID_PARAMETER;

    STREAM_DMA_CACHE_SLOT *c = &gStreamDmaCache[idx];
    if (c->Va != NULL) {
        if (c->AllocBytes >= bytes && c->Cache == cache && DadaIcpDmaFits(c->Pa, c->AllocBytes)) {
            *out_va = c->Va;
            *out_pa = c->Pa;
            *out_alloc_bytes = c->AllocBytes;
            RtlZeroMemory(c, sizeof(*c));
            RtlZeroMemory(*out_va, bytes);
            if (clean_cache && cache == MmCached) {
                StreamCacheCleanInvalidate(*out_va, bytes);
            }
            return STATUS_SUCCESS;
        }
        StreamDmaCacheFreeSlot(idx);
    }

    PUCHAR va = AllocateIcpDma(bytes, cache);
    if (!va) {
        StreamDmaCacheFreeAll();
        va = AllocateIcpDma(bytes, cache);
        if (!va) return STATUS_INSUFFICIENT_RESOURCES;
    }
    ULONGLONG pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    RtlZeroMemory(va, bytes);
    if (clean_cache && cache == MmCached) {
        StreamCacheCleanInvalidate(va, bytes);
    }
    *out_va = va;
    *out_pa = pa;
    *out_alloc_bytes = bytes;
    return STATUS_SUCCESS;
}

static VOID StreamDmaCacheRelease(ULONG idx, _Inout_ PUCHAR *va_io, ULONGLONG pa,
                                  ULONG alloc_bytes, MEMORY_CACHING_TYPE cache) {
    if (!va_io || *va_io == NULL) return;
    PUCHAR va = *va_io;
    *va_io = NULL;
    const ULONG cache_cap = (idx == STREAM_DMA_SLOT_MID_NV12 || idx == STREAM_DMA_SLOT_MID_NV12_B ||
                             idx == STREAM_DMA_SLOT_OUT_NV12 || idx == STREAM_DMA_SLOT_OUT_NV12_B)
                                ? (80u * 1024u * 1024u)
                                : (32u * 1024u * 1024u);
    if (idx < STREAM_DMA_SLOT_COUNT && alloc_bytes > 0u &&
        alloc_bytes <= cache_cap &&
        gStreamDmaCache[idx].Va == NULL) {
        gStreamDmaCache[idx].Va = va;
        gStreamDmaCache[idx].Pa = pa;
        gStreamDmaCache[idx].AllocBytes = alloc_bytes;
        gStreamDmaCache[idx].Cache = cache;
        return;
    }
    if (cache == MmCached) {
        StreamCacheCleanInvalidate(va, alloc_bytes);
    }
    MmFreeContiguousMemorySpecifyCache(va, alloc_bytes, cache);
}

static VOID TraceAppendDec32(CHAR *buf, ULONG cap, ULONG *pos, ULONG val) {
    CHAR tmp[16];
    ULONG n = 0u;
    if (val == 0u) {
        tmp[n++] = '0';
    } else {
        while (val > 0u && n < sizeof(tmp)) {
            tmp[n++] = (CHAR)('0' + (val % 10u));
            val /= 10u;
        }
    }
    while (n > 0u && *pos + 1u < cap) {
        buf[(*pos)++] = tmp[--n];
    }
}

static VOID PersistStreamPerfSummaryLocked(VOID) {
    if (gStream.PerfFrames < 3u) return;
    const ULONG n = gStream.PerfFrames;
    const ULONG poll_us = (ULONG)((gStream.PerfPollTicks / 10ULL) / (ULONGLONG)n);
    const ULONG ofe_us  = (ULONG)((gStream.PerfOfeTicks  / 10ULL) / (ULONGLONG)n);
    const ULONG ipe_us  = (ULONG)((gStream.PerfIpeTicks  / 10ULL) / (ULONGLONG)n);
    const ULONG post_us = (ULONG)((gStream.PerfPostTicks / 10ULL) / (ULONGLONG)n);
    const ULONG a3_us   = (ULONG)((gStream.Perf3aTicks   / 10ULL) / (ULONGLONG)n);
    const ULONG copy_us = (ULONG)((gStream.PerfCopyTicks / 10ULL) / (ULONGLONG)n);
    const ULONG tot_us  = poll_us + ofe_us + ipe_us + post_us + a3_us + copy_us;
    CHAR buf[256];
    ULONG pos = 0u;
    const ULONG cap = sizeof(buf);
    TraceAppendStr(buf, cap, &pos, "lens="); TraceAppendDec32(buf, cap, &pos, gStream.LensId);
    TraceAppendStr(buf, cap, &pos, " nat=");  TraceAppendDec32(buf, cap, &pos, gStream.NativeWidth);
    TraceAppendStr(buf, cap, &pos, "x");      TraceAppendDec32(buf, cap, &pos, gStream.NativeHeight);
    TraceAppendStr(buf, cap, &pos, " out=");  TraceAppendDec32(buf, cap, &pos, gStream.OutputWidth);
    TraceAppendStr(buf, cap, &pos, "x");      TraceAppendDec32(buf, cap, &pos, gStream.OutputHeight);
    TraceAppendStr(buf, cap, &pos, "@");      TraceAppendDec32(buf, cap, &pos, gStream.RequestedFps);
    TraceAppendStr(buf, cap, &pos, " n=");    TraceAppendDec32(buf, cap, &pos, n);
    TraceAppendStr(buf, cap, &pos, " poll_us="); TraceAppendDec32(buf, cap, &pos, poll_us);
    TraceAppendStr(buf, cap, &pos, " ofe_us=");  TraceAppendDec32(buf, cap, &pos, ofe_us);
    TraceAppendStr(buf, cap, &pos, " ipe_us=");  TraceAppendDec32(buf, cap, &pos, ipe_us);
    TraceAppendStr(buf, cap, &pos, " post_us="); TraceAppendDec32(buf, cap, &pos, post_us);
    TraceAppendStr(buf, cap, &pos, " a3_us=");   TraceAppendDec32(buf, cap, &pos, a3_us);
    TraceAppendStr(buf, cap, &pos, " copy_us="); TraceAppendDec32(buf, cap, &pos, copy_us);
    TraceAppendStr(buf, cap, &pos, " tot_us=");  TraceAppendDec32(buf, cap, &pos, tot_us);
    if (gStream.PerfLumaSeqCount > 0u) {
        TraceAppendStr(buf, cap, &pos, " Y=");
        const ULONG cnt = (gStream.PerfLumaSeqCount < 16u) ? gStream.PerfLumaSeqCount : 16u;
        for (ULONG i = 0u; i < cnt; i++) {
            if (i > 0u) TraceAppendStr(buf, cap, &pos, ",");
            TraceAppendDec32(buf, cap, &pos, gStream.PerfLumaSeq[i]);
        }
    }
    TraceAppendStr(buf, cap, &pos, "\r\n");
    if (pos > 0u) {
        (VOID)WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\stream_perf.txt",
                              (const UCHAR *)buf, pos);
    }
}

static VOID WarmIcpIdleTimerCallback(_In_ WDFTIMER Timer) {
    UNREFERENCED_PARAMETER(Timer);
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (gWarmIcpHeld && !gStream.Active) {
        gWarmIcpHeld = FALSE;
        const BOOLEAN shut0 = gCores[0].Booted && !gCores[0].HwWedged;
        const BOOLEAN shut1 = gCores[1].Booted && !gCores[1].HwWedged;
        if (shut0 || shut1) {
            DADA_ISP_BOOT_REPLY dummy;
            (VOID)ShutdownIcpInternal(CoreMaskFromFlags(shut0, shut1), &dummy);
        }
        if (gWarmIcpBusHeld) {
            if (!gCores[0].HwWedged && !gCores[1].HwWedged) {
                DadaIspIcpBusRelease();
            }
            gWarmIcpBusHeld = FALSE;
        }
        ReleaseIspHrTimerLocked();
    }
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
}

static VOID EnsureWarmIcpTimerLocked(VOID) {
    if (gWarmIcpTimer != NULL || gIspDevice == NULL) return;
    WDF_TIMER_CONFIG tcfg;
    WDF_TIMER_CONFIG_INIT(&tcfg, WarmIcpIdleTimerCallback);
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.ParentObject = gIspDevice;
    (VOID)WdfTimerCreate(&tcfg, &attrs, &gWarmIcpTimer);
}

static VOID StreamTeardownHardwareLocked(VOID) {
    if (!gStream.Active) return;

    PersistStreamPerfSummaryLocked();
    (VOID)DadaFlashForceOff();

    /* Drain any in-flight pipelined IPE0/OFE frames before stopping sensor/handles */
    if (gStream.PipeIpeInFlight) {
        (VOID)StreamIpeWaitFrame(gStream.NativeWidth, gStream.NativeHeight,
                                 gStream.OutputWidth, gStream.OutputHeight, 500u);
        gStream.PipeIpeInFlight = FALSE;
    }
    if (gStream.PipeOfeInFlight) {
        const ULONGLONG drain_mid_pa = (gStream.PipeOfeMidIdx == 1u && gStream.MidNv12BPa != 0ULL)
                                           ? gStream.MidNv12BPa : gStream.MidNv12Pa;
        (VOID)StreamOfeWaitFrame(gStream.NativeWidth, gStream.NativeHeight,
                                 gStream.PipeOfeRawPa, drain_mid_pa, 500u);
        gStream.PipeOfeInFlight = FALSE;
    }

    if (!gStream.Synthetic && gStream.LensId < DADA_LENS_COUNT) {
        (VOID)DadaVcmParkAndStandby(gStream.LensId);
        (VOID)DadaOisShutdown(gStream.LensId);
    }

    /* Stop sensor/CSID/TFE while IcpBus/clocks/GDSCs are still active */
    if (gStream.SensorStream != NULL) {
        DadaSensorStreamStop(gStream.SensorStream);
        gStream.SensorStream = NULL;
    }

    if (gStream.Icp0CsrVa != NULL) {
        MmUnmapIoSpace(gStream.Icp0CsrVa, DADA_ICP0_CSR_SIZE);
        gStream.Icp0CsrVa = NULL;
    }
    if (gStream.Icp1CsrVa != NULL) {
        MmUnmapIoSpace(gStream.Icp1CsrVa, DADA_ICP0_CSR_SIZE);
        gStream.Icp1CsrVa = NULL;
    }

    StreamDestroyIcpHandles();
    {
        const BOOLEAN shut0 = gStream.BootedIcp0ByStream && !gCores[0].HwWedged;
        const BOOLEAN shut1 = gStream.BootedIcp1ByStream && !gCores[1].HwWedged;
        const BOOLEAN can_keep_warm = (!gShuttingDownDevice && gIspDevice != NULL &&
                                       gStream.BusAcquiredByStream && (shut0 || shut1) &&
                                       !gCores[0].HwWedged && !gCores[1].HwWedged);
        if (can_keep_warm) {
            EnsureWarmIcpTimerLocked();
            if (gWarmIcpTimer != NULL) {
                /* Keep ICP0/ICP1 + CAMNOC bus warm for 8s so lens switches, Photo <-> Video
                 * switches, and still captures skip ~1.2s cold PAS/MDT reboot completely! */
                gWarmIcpHeld = TRUE;
                gWarmIcpBusHeld = TRUE;
                gStream.BusAcquiredByStream = FALSE;
                gStream.BootedIcp0ByStream = FALSE;
                gStream.BootedIcp1ByStream = FALSE;
                (VOID)WdfTimerStart(gWarmIcpTimer, WDF_REL_TIMEOUT_IN_MS(8000));
            }
        }
        if (!gWarmIcpHeld) {
            if (shut0 || shut1) {
                DADA_ISP_BOOT_REPLY dummy;
                (VOID)ShutdownIcpInternal(CoreMaskFromFlags(shut0, shut1), &dummy);
            }
            if (gStream.BusAcquiredByStream) {
                if (!gCores[0].HwWedged && !gCores[1].HwWedged) {
                    DadaIspIcpBusRelease();
                }
                gStream.BusAcquiredByStream = FALSE;
            }
            ReleaseIspHrTimerLocked();
        }
    }

    if (!gCores[0].HwWedged && !gCores[1].HwWedged) {
        StreamDmaCacheRelease(STREAM_DMA_SLOT_RAW_SYNTH, &gStream.RawSynthVa, gStream.RawSynthPa,
                              gStream.RawAllocBytes, MmCached);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_MID_NV12, &gStream.MidNv12Va, gStream.MidNv12Pa,
                              gStream.Nv12AllocBytes, gStream.MidNv12Caching);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_MID_NV12_B, &gStream.MidNv12BVa, gStream.MidNv12BPa,
                              gStream.MidNv12BAllocBytes, gStream.MidNv12Caching);
        {
            const ULONG free_bytes = gStream.OutAllocBytes
                                         ? gStream.OutAllocBytes
                                         : (((gStream.Flags & DADA_ISP_STREAM_FLAG_RAW_ONLY) != 0u) ? gStream.RawAllocBytes : gStream.Nv12AllocBytes);
            StreamDmaCacheRelease(STREAM_DMA_SLOT_OUT_NV12, &gStream.OutNv12Va, gStream.OutNv12Pa,
                                  free_bytes, gStream.OutNv12Caching);
        }
        StreamDmaCacheRelease(STREAM_DMA_SLOT_OUT_NV12_B, &gStream.OutNv12BVa, gStream.OutNv12BPa,
                              gStream.OutAllocBBytes, gStream.OutNv12Caching);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_CDM, &gStream.CdmVa, gStream.CdmPa,
                              gStream.CdmAllocBytes ? gStream.CdmAllocBytes : DADA_ISP_CDM_BUF_BYTES, MmNonCached);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_IPE_CDM, &gStream.IpeCdmVa, gStream.IpeCdmPa,
                              gStream.IpeCdmAllocBytes ? gStream.IpeCdmAllocBytes : DADA_ISP_CDM_BUF_BYTES, MmNonCached);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_IPE_SCRATCH, &gStream.IpeScratchVa, gStream.IpeScratchPa,
                              gStream.IpeScratchAllocBytes, MmCached);
        StreamDmaCacheRelease(STREAM_DMA_SLOT_REF_DS64, &gStream.RefDs64Va, gStream.RefDs64Pa,
                              gStream.RefDs64AllocBytes, MmCached);
    }

    RtlZeroMemory(&gStream, sizeof(gStream));
}

static NTSTATUS QuiesceAndCloseStream(_In_ ULONG req_handle,
                                      _In_ BOOLEAN check_handle,
                                      _In_opt_ WDFFILEOBJECT match_file,
                                      _In_ BOOLEAN wait_if_already_closing,
                                      _Out_opt_ ULONG *out_delivered,
                                      _Out_opt_ ULONG *out_dropped) {
    if (out_delivered) *out_delivered = 0u;
    if (out_dropped) *out_dropped = 0u;

    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (!gStream.Active ||
        (check_handle && req_handle != 0u && gStream.Handle != req_handle) ||
        (match_file != NULL && gStream.OwnerFile != match_file)) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        return STATUS_INVALID_HANDLE;
    }
    if (gStream.Closing) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        if (wait_if_already_closing) {
            for (ULONG w = 0u; w < 5000u && gStream.Active; w++) {
                SleepMs(1u);
            }
            return STATUS_SUCCESS;
        }
        return STATUS_INVALID_HANDLE;
    }

    gStream.Closing = TRUE;
    if (out_delivered) *out_delivered = gStream.FramesDelivered;
    if (out_dropped) *out_dropped = gStream.DroppedFrames;
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);

    for (ULONG w = 0u; w < 5000u && gStream.InFlightFrames > 0; w++) {
        SleepMs(1u);
    }

    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (gStream.Active) {
        StreamTeardownHardwareLocked();
    }
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    return STATUS_SUCCESS;
}

NTSTATUS DadaIspStreamOpen(_In_opt_ WDFFILEOBJECT file_obj,
                           _In_ const DADA_ISP_STREAM_OPEN_REQ *req,
                           _Out_ DADA_ISP_STREAM_OPEN_REPLY *reply) {
    const DADA_ISP_STREAM_OPEN_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->LensId = in_req.LensId;

    if (in_req.LensId >= DADA_LENS_COUNT) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(in_req.LensId);
    if (!lens) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    for (ULONG w = 0u; w < 200u && gStream.Active && gStream.Closing; w++) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        SleepMs(1u);
        if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    }
    if (gStream.Active || InterlockedCompareExchange(&gIspBusy, 0, 0) != 0) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    RtlZeroMemory(&gStream, sizeof(gStream));
    const BOOLEAN synthetic = (in_req.Flags & DADA_ISP_STREAM_FLAG_SYNTHETIC) != 0u;
    const BOOLEAN raw_only  = (in_req.Flags & DADA_ISP_STREAM_FLAG_RAW_ONLY) != 0u;
    const BOOLEAN gray_l8   = (in_req.Flags & DADA_ISP_STREAM_FLAG_GRAY_L8) != 0u;
    if (raw_only && gray_l8) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const BOOLEAN still_mode = (in_req.Flags & DADA_ISP_STREAM_FLAG_STILL) != 0u;
    const BOOLEAN flash_sync = (in_req.Flags & DADA_ISP_STREAM_FLAG_FLASH_SYNC) != 0u;
    BOOLEAN use_ofe = (!raw_only && (in_req.Flags & DADA_ISP_STREAM_FLAG_USE_OFE) != 0u);
    BOOLEAN use_ipe = (!raw_only && (in_req.Flags & DADA_ISP_STREAM_FLAG_USE_IPE) != 0u);
    if (!raw_only && !synthetic && (!use_ofe || !use_ipe)) {
        /* R2 strict HW ISP enforcement: never allow silent SW demosaic fallback on live streams */
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const BOOLEAN enable_3a = (!raw_only && (in_req.Flags & DADA_ISP_STREAM_FLAG_DISABLE_3A) == 0u);
    ULONG slots = (still_mode || in_req.Width > 4096u || in_req.Height > 4096u)
                      ? 1u
                      : ((in_req.SlotCount >= 1u && in_req.SlotCount <= DADA_SENSOR_RING_MAX_SLOTS)
                             ? in_req.SlotCount : 3u);
    const ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 10000u)
                                 ? in_req.TimeoutMs
                                 : ((still_mode || in_req.Width > 4096u || in_req.Height > 4096u) ? 4000u : 2000u);

    gStream.Active = TRUE;
    gStream.Handle = gNextStreamHandle++;
    if (gNextStreamHandle == 0u) gNextStreamHandle = 1u;
    gStream.OwnerFile = file_obj;
    gStream.LensId = in_req.LensId;
    gStream.Flags = in_req.Flags;
    gStream.TimeoutMs = timeout_ms;
    gStream.RequestedFps = in_req.Fps;
    gStream.ActiveSlotCount = slots;
    gStream.Synthetic = synthetic;
    gStream.UseOfe = use_ofe;
    gStream.UseIpe = use_ipe;
    gStream.GrayL8 = gray_l8;
    gStream.Enable3a = enable_3a;
    gStream.FlashSync = flash_sync;
    gStream.FlashTriggered = FALSE;
    gStream.IpeRefFlags = DADA_STREAM_IPE_REF_FLAGS;

    NTSTATUS status = STATUS_SUCCESS;
    DADA_SENSOR_MODE_INFO mode_info;
    RtlZeroMemory(&mode_info, sizeof(mode_info));

    /* Step 1: Acquire 1ms timer resolution + ICP/CAMNOC bus & boot ICP cores (or reuse warm ICP!) */
    reply->Step = 1u;
    AcquireIspHrTimerLocked();
    if (gWarmIcpTimer != NULL) {
        (VOID)WdfTimerStop(gWarmIcpTimer, FALSE);
    }
    if (!synthetic || use_ofe || use_ipe) {
        if (gWarmIcpHeld && gWarmIcpBusHeld) {
            /* Reuse warm booted ICP0/ICP1 + CAMNOC bus (0 ms!) */
            gWarmIcpHeld = FALSE;
            gWarmIcpBusHeld = FALSE;
            gStream.BusAcquiredByStream = TRUE;
            if (gCores[0].Booted) gStream.BootedIcp0ByStream = TRUE;
            if (gCores[1].Booted) gStream.BootedIcp1ByStream = TRUE;
            status = STATUS_SUCCESS;
        } else {
            status = DadaIspIcpBusAcquire();
            if (NT_SUCCESS(status)) {
                gStream.BusAcquiredByStream = TRUE;
            }
        }
        if (NT_SUCCESS(status)) {
            if (use_ofe || use_ipe) {
                const BOOLEAN need_boot0 = (use_ipe && !gCores[0].Booted);
                const BOOLEAN need_boot1 = (use_ofe && !gCores[1].Booted);
                if (need_boot0 || need_boot1) {
                    DADA_ISP_BOOT_REPLY boot_rep;
                    status = BootIcpInternal(CoreMaskFromFlags(need_boot0, need_boot1), &boot_rep);
                    /* Track every core that actually booted so partial failure shuts it down cleanly */
                    if (need_boot0 && gCores[0].Booted) gStream.BootedIcp0ByStream = TRUE;
                    if (need_boot1 && gCores[1].Booted) gStream.BootedIcp1ByStream = TRUE;
                }
            }
            if (NT_SUCCESS(status)) {
                if (use_ipe && gCores[0].Booted && !gStream.Icp0CsrVa) {
                    gStream.Icp0CsrVa = MapMmio(gCores[0].CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
                }
                if (use_ofe && gCores[1].Booted && !gStream.Icp1CsrVa) {
                    gStream.Icp1CsrVa = MapMmio(gCores[1].CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
                }
            }
        }
        if (!NT_SUCCESS(status)) {
            if (synthetic) {
                use_ofe = FALSE;
                use_ipe = FALSE;
                gStream.UseOfe = FALSE;
                gStream.UseIpe = FALSE;
                if (gStream.BootedIcp0ByStream || gStream.BootedIcp1ByStream) {
                    DADA_ISP_BOOT_REPLY dummy;
                    (VOID)ShutdownIcpInternal(CoreMaskFromFlags(gStream.BootedIcp0ByStream, gStream.BootedIcp1ByStream), &dummy);
                    gStream.BootedIcp0ByStream = FALSE;
                    gStream.BootedIcp1ByStream = FALSE;
                }
                if (gStream.BusAcquiredByStream) {
                    DadaIspIcpBusRelease();
                    gStream.BusAcquiredByStream = FALSE;
                }
                status = STATUS_SUCCESS;
            } else {
                goto fail;
            }
        }
    }

    /* Step 2: Start live sensor ring stream & query active mode geometry */
    BOOLEAN highres_ica_retried = FALSE;
    ULONG sensor_req_w = in_req.Width;
    ULONG sensor_req_h = in_req.Height;
    if (sensor_req_w > 4096u || sensor_req_h > 4096u) {
        /* Free cached 1080p/4K DMA slots upfront so 8K/50MP allocations see unfragmented <4GB RAM */
        StreamDmaCacheFreeAll();
    }
retry_sensor_mode:
    reply->Step = 2u;
    if (!synthetic) {
        DADA_SENSOR_STREAM_CFG scfg;
        RtlZeroMemory(&scfg, sizeof(scfg));
        scfg.SlotCount = slots;
        status = DadaSensorStreamStartMode(&gStream.SensorStream, in_req.LensId,
                                           sensor_req_w, sensor_req_h, in_req.Fps, &scfg);
        if (status == STATUS_INSUFFICIENT_RESOURCES) {
            StreamDmaCacheFreeAll();
            status = DadaSensorStreamStartMode(&gStream.SensorStream, in_req.LensId,
                                               sensor_req_w, sensor_req_h, in_req.Fps, &scfg);
        }
        if (status == STATUS_INSUFFICIENT_RESOURCES &&
            !still_mode && !highres_ica_retried &&
            (sensor_req_w > 4096u || sensor_req_h > 4096u)) {
            /* Graceful 8K video resilience: if <4GB contiguous RAM cannot hold 8192x6144 RAW10,
             * fall back to 4096x2304 native sensor + Titan 980 IPE0 ICA 1.875x hardware upscale. */
            highres_ica_retried = TRUE;
            sensor_req_w = 4096u;
            sensor_req_h = 2304u;
            StreamDmaCacheFreeAll();
            goto retry_sensor_mode;
        }
        if (!NT_SUCCESS(status)) goto fail;
        if (!DadaSensorStreamGetModeInfo(gStream.SensorStream, &mode_info)) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto fail;
        }
    } else {
        mode_info.width = lens->default_width;
        mode_info.height = lens->default_height;
        mode_info.stride = lens->default_stride;
        mode_info.frame_bytes = (mode_info.stride * mode_info.height + 0xFFu) & ~0xFFu;
        mode_info.bayer_order = lens->default_bayer_order;
    }

    const ULONG native_w = mode_info.width;
    const ULONG native_h = mode_info.height;
    const ULONG native_stride = mode_info.stride;
    if (native_w < 64u || native_h < 64u || native_w > 8192u || native_h > 8192u ||
        (native_w & 1u) != 0u || (native_h & 1u) != 0u || native_stride == 0u) {
        status = STATUS_INVALID_PARAMETER;
        goto fail;
    }
    const ULONGLONG raw_bytes64 = ((ULONGLONG)mode_info.frame_bytes + 0xFFULL) & ~0xFFULL;
    const ULONG mid_nv12_stride = DadaHfiNv12DmaStride(native_w);
    const ULONGLONG native_nv12_64 = (ULONGLONG)mid_nv12_stride * (ULONGLONG)native_h +
                                     (ULONGLONG)mid_nv12_stride * (ULONGLONG)(native_h / 2u);
    ULONG out_w = raw_only ? native_w : (in_req.Width ? (in_req.Width & ~1u) : native_w);
    ULONG out_h = raw_only ? native_h : (in_req.Height ? (in_req.Height & ~1u) : native_h);
    if (out_w < 16u || out_h < 16u || out_w > 8192u || out_h > 8192u) {
        status = STATUS_INVALID_PARAMETER;
        goto fail;
    }
    const ULONG out_stride = raw_only ? native_stride : out_w;
    const ULONG out_nv12_stride = DadaHfiNv12DmaStride(out_w);
    const ULONGLONG out_nv12_dma_64 = (ULONGLONG)out_nv12_stride * (ULONGLONG)out_h +
                                      (ULONGLONG)out_nv12_stride * (ULONGLONG)(out_h / 2u);
    const ULONGLONG out_nv12_64 = (ULONGLONG)out_stride * (ULONGLONG)out_h +
                                  ((ULONGLONG)out_stride * (ULONGLONG)out_h) / 2ULL;
    const ULONGLONG out_fbytes64 = raw_only
                                       ? raw_bytes64
                                       : (gray_l8
                                              ? ((ULONGLONG)out_stride * (ULONGLONG)out_h)
                                              : out_nv12_64);
    if (raw_bytes64 == 0ULL || raw_bytes64 > 0x20000000ULL ||
        mid_nv12_stride == 0u || out_nv12_stride == 0u ||
        native_nv12_64 > 0x20000000ULL || out_nv12_dma_64 > 0x20000000ULL ||
        out_nv12_64 > 0x20000000ULL || out_fbytes64 > 0x20000000ULL) {
        status = STATUS_INVALID_PARAMETER;
        goto fail;
    }

    const ULONG raw_bytes = (ULONG)raw_bytes64;
    const ULONG out_fbytes = (ULONG)out_fbytes64;
    const ULONG raw_alloc = (ULONG)((raw_bytes64 + 0x1000ULL + 0xFFFULL) & ~0xFFFULL);
    const ULONG nv12_alloc = (ULONG)((native_nv12_64 + 0x1000ULL + 0xFFFULL) & ~0xFFFULL);

    if (native_w > 4096u || native_h > 4096u) {
        slots = 1u;
        gStream.ActiveSlotCount = 1u;
        if (in_req.TimeoutMs == 0u && gStream.TimeoutMs < 4000u) {
            gStream.TimeoutMs = 4000u;
        }
    }

    gStream.NativeWidth = native_w;
    gStream.NativeHeight = native_h;
    gStream.NativeStride = native_stride;
    gStream.RawFrameBytes = raw_bytes;
    gStream.OutputWidth = out_w;
    gStream.OutputHeight = out_h;
    gStream.OutputStride = out_stride;
    gStream.MidNv12Stride = mid_nv12_stride;
    gStream.OutNv12Stride = out_nv12_stride;
    gStream.OutputFrameBytes = out_fbytes;
    gStream.BayerOrder = mode_info.bayer_order;
    gStream.IsFallback = (mode_info.is_fallback != 0u) || synthetic ||
                         (in_req.Width > 4096u && native_w <= 4096u) ||
                         (in_req.Height > 4096u && native_h <= 4096u);
    gStream.RawAllocBytes = raw_alloc;
    gStream.Nv12AllocBytes = nv12_alloc;

    /* Step 3: Allocate <4 GiB contiguous MmCached DMA pool matching SMMU CB0 WB-WA Outer-Shareable (high-water cached across streams) */
    reply->Step = 3u;
    if (!raw_only) {
        const MEMORY_CACHING_TYPE nv12_cache = MmCached;
        gStream.MidNv12Caching = nv12_cache;
        status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_MID_NV12, nv12_alloc, nv12_cache,
                                       (use_ofe || use_ipe) ? TRUE : FALSE,
                                       &gStream.MidNv12Va, &gStream.MidNv12Pa, &gStream.Nv12AllocBytes);
        if (!NT_SUCCESS(status)) {
            if (status == STATUS_INSUFFICIENT_RESOURCES &&
                !still_mode && !synthetic && !highres_ica_retried &&
                (native_w > 4096u || native_h > 4096u)) {
                highres_ica_retried = TRUE;
                if (gStream.SensorStream) {
                    DadaSensorStreamStop(gStream.SensorStream);
                    gStream.SensorStream = NULL;
                }
                StreamDmaCacheFreeAll();
                sensor_req_w = 4096u;
                sensor_req_h = 2304u;
                goto retry_sensor_mode;
            }
            goto fail;
        }
    }
    if (use_ipe || (synthetic && raw_only)) {
        const ULONG out_alloc = raw_only ? raw_alloc : (ULONG)((out_nv12_dma_64 + 0x1000ULL + 0xFFFULL) & ~0xFFFULL);
        const MEMORY_CACHING_TYPE out_cache = raw_only ? MmNonCached : MmCached;
        gStream.OutNv12Caching = out_cache;
        status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_OUT_NV12, out_alloc, out_cache, TRUE,
                                       &gStream.OutNv12Va, &gStream.OutNv12Pa, &gStream.OutAllocBytes);
        if (!NT_SUCCESS(status)) {
            if (status == STATUS_INSUFFICIENT_RESOURCES &&
                !still_mode && !synthetic && !highres_ica_retried &&
                (native_w > 4096u || native_h > 4096u)) {
                highres_ica_retried = TRUE;
                if (gStream.MidNv12Va) {
                    StreamDmaCacheRelease(STREAM_DMA_SLOT_MID_NV12, &gStream.MidNv12Va,
                                          gStream.MidNv12Pa, gStream.Nv12AllocBytes, gStream.MidNv12Caching);
                    gStream.MidNv12Pa = 0ULL;
                    gStream.Nv12AllocBytes = 0u;
                }
                if (gStream.SensorStream) {
                    DadaSensorStreamStop(gStream.SensorStream);
                    gStream.SensorStream = NULL;
                }
                StreamDmaCacheFreeAll();
                sensor_req_w = 4096u;
                sensor_req_h = 2304u;
                goto retry_sensor_mode;
            }
            goto fail;
        }
    }
    if (use_ofe || use_ipe) {
        status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_CDM, DADA_ISP_CDM_BUF_BYTES, MmNonCached, FALSE,
                                       &gStream.CdmVa, &gStream.CdmPa, &gStream.CdmAllocBytes);
        if (!NT_SUCCESS(status)) goto fail;
    }
    if (use_ipe) {
        const ULONG ref_mask = IpeOutRefMaskForFlags(gStream.IpeRefFlags) | IpeInRefMaskForFlags(gStream.IpeRefFlags);
        if (ref_mask != 0u) {
            ULONG ref_offs[8] = {0};
            ULONG ref_needed = 0u;
            ComputeIpeRefScratchLayout(native_w, native_h, DADA_STREAM_IPE_REF_DS_FMT, ref_mask, ref_offs, &ref_needed);
            if (ref_needed > 0u) {
                status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_REF_DS64, ref_needed, MmCached, TRUE,
                                               &gStream.RefDs64Va, &gStream.RefDs64Pa, &gStream.RefDs64AllocBytes);
                if (!NT_SUCCESS(status)) goto fail;
            }
        }
    }
    if (synthetic && use_ofe) {
        status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_RAW_SYNTH, raw_alloc, MmCached, TRUE,
                                       &gStream.RawSynthVa, &gStream.RawSynthPa, &gStream.RawAllocBytes);
        if (!NT_SUCCESS(status)) goto fail;
    }

    /* Step 4: Initialize 3A control context (FPS-aware, per-lens D65/carry-over seed, closed-loop AWB) BEFORE OFE/IPE0 setup */
    reply->Step = 4u;
    DADA_3A_HW_IQ_PARAMS init_iq;
    DADA_HFI_IQ_3A_CFG init_hfi_iq;
    ULONG init_exp_lines = 0u, init_gain_q8 = 0u, init_vcm_dac = 0u;
    if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);
    (VOID)Dada3aInit(&gStream.Ctx3a, in_req.LensId, NULL, NULL);
    (VOID)Dada3aConfigureFps(&gStream.Ctx3a, in_req.Fps);
    (VOID)Dada3aSetClosedLoopAwb(&gStream.Ctx3a, (!raw_only && !gray_l8 && enable_3a && (use_ofe || use_ipe)) ? 1u : 0u);
    if (!synthetic && !raw_only && !gray_l8 && enable_3a) {
        const ISP_LAST_3A_STATE *last = &gLast3aState[in_req.LensId];
        if (last->Valid) {
            (VOID)Dada3aSeedState(&gStream.Ctx3a, last->ExpLines, last->GainQ8,
                                  last->GainRQ8, last->GainGQ8, last->GainBQ8, last->VcmDac);
        } else {
            uint32_t d65_r = DADA_3A_Q8_ONE, d65_g = DADA_3A_Q8_ONE, d65_b = DADA_3A_Q8_ONE;
            if (Dada3aGetDefaultD65Gains(in_req.LensId, &d65_r, &d65_g, &d65_b) == 0) {
                (VOID)Dada3aSeedState(&gStream.Ctx3a, 0u, 0u, d65_r, d65_g, d65_b, 0u);
            }
        }
    }
    if (!still_mode) {
        gLast3aLumaQ8[in_req.LensId] = 0u;
        gLast3aSharpness[in_req.LensId] = 0ULL;
    }
    if (gPending3aSet[in_req.LensId]) {
        (VOID)Dada3aSetManual(&gStream.Ctx3a, &gPending3a[in_req.LensId]);
        gPending3a[in_req.LensId].af_trigger = 0u;
    }
    gStream.Applied3aGen = gPending3aGen[in_req.LensId];
    init_exp_lines = gStream.Ctx3a.out.exp_lines;
    init_gain_q8 = gStream.Ctx3a.out.gain_q8;
    init_vcm_dac = gStream.Ctx3a.out.vcm_dac;
    (VOID)Dada3aBuildHwIqParams(&gStream.Ctx3a, &init_iq);
    BuildHfiIq3aFromParams(&init_iq, &init_hfi_iq);
    if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);

    /* Apply initial exposure/gain to live sensor immediately so frame 0 starts at seeded AE */
    if (!synthetic && !raw_only && enable_3a && gStream.SensorStream != NULL && init_exp_lines != 0u && init_gain_q8 != 0u) {
        (VOID)DadaSensorBusApplyExposureGain(gStream.SensorStream, in_req.LensId, init_exp_lines, init_gain_q8);
    }

    /* Step 5: Configure OFE/IPE0 from mode_info + initial 3A IQ and initialize VCM/OIS */
    reply->Step = 5u;
    ULONG ofe_cdm_req = 0u, ipe_scratch_req = 0u, ipe_cdm_req = 0u;
    if (use_ofe) {
        status = StreamOfeOpenAndConfig(native_w, native_h, mode_info.bayer_order,
                                        (!synthetic && !gray_l8 && enable_3a) ? &init_hfi_iq : NULL,
                                        gStream.TimeoutMs, &ofe_cdm_req);
    }
    if (NT_SUCCESS(status) && use_ipe) {
        status = StreamIpeOpenAndConfig(native_w, native_h, out_w, out_h, gStream.IpeRefFlags, &init_hfi_iq, gStream.TimeoutMs,
                                        &ipe_scratch_req, &ipe_cdm_req);
    }
    if (NT_SUCCESS(status) && (use_ofe || use_ipe)) {
        const ULONG max_cdm_req = (ipe_cdm_req > ofe_cdm_req) ? ipe_cdm_req : ofe_cdm_req;
        if (max_cdm_req > DADA_ISP_CDM_BUF_MAX_BYTES || ipe_scratch_req > DADA_IPE_SCRATCH_MAX_BYTES) {
            status = STATUS_INSUFFICIENT_RESOURCES;
        } else {
            if (max_cdm_req > gStream.CdmAllocBytes) {
                const ULONG bigger_cdm = NormalizeCdmBufBytes(max_cdm_req);
                StreamDmaCacheRelease(STREAM_DMA_SLOT_CDM, &gStream.CdmVa, gStream.CdmPa,
                                      gStream.CdmAllocBytes, MmNonCached);
                gStream.CdmPa = 0ULL;
                gStream.CdmAllocBytes = 0u;
                status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_CDM, bigger_cdm, MmNonCached, FALSE,
                                               &gStream.CdmVa, &gStream.CdmPa, &gStream.CdmAllocBytes);
            }
            if (NT_SUCCESS(status) && use_ipe) {
                const ULONG need_scratch = NormalizeIpeScratchBytes(ipe_scratch_req);
                status = StreamDmaCacheAcquire(STREAM_DMA_SLOT_IPE_SCRATCH, need_scratch, MmCached, TRUE,
                                               &gStream.IpeScratchVa, &gStream.IpeScratchPa, &gStream.IpeScratchAllocBytes);
            }
        }
    }
    /* Enable dual-core ICP1(OFE) || ICP0(IPE0) ping-pong pipelining for all live video streams (>=24fps)
     * when >= 3 sensor ring slots are active and a 2nd mid-NV12 + dedicated IPE CDM fit below 4 GiB. */
    if (NT_SUCCESS(status) && !synthetic && !raw_only && !gray_l8 && !still_mode &&
        use_ofe && use_ipe && gStream.RequestedFps >= 24u &&
        native_w <= 4096u && native_h <= 4096u &&
        DadaSensorStreamGetSlotCount(gStream.SensorStream) >= 3u) {
        const ULONG ipe_cdm_need = gStream.CdmAllocBytes ? gStream.CdmAllocBytes : DADA_ISP_CDM_BUF_BYTES;
        if (NT_SUCCESS(StreamDmaCacheAcquire(STREAM_DMA_SLOT_MID_NV12_B, nv12_alloc, MmCached, TRUE,
                                             &gStream.MidNv12BVa, &gStream.MidNv12BPa, &gStream.MidNv12BAllocBytes)) &&
            NT_SUCCESS(StreamDmaCacheAcquire(STREAM_DMA_SLOT_IPE_CDM, ipe_cdm_need, MmNonCached, FALSE,
                                             &gStream.IpeCdmVa, &gStream.IpeCdmPa, &gStream.IpeCdmAllocBytes))) {
            gStream.PipelineEnabled = TRUE;
            /* Acquire 2nd IPE0 output buffer for full 3-stage pipelining ONLY on 60fps modes (>=45fps):
             * 30fps modes already hit locked 30.0 fps with 2-stage pipelining and lower latency! */
            if (gStream.RequestedFps >= 45u &&
                gStream.OutNv12Caching == MmCached && gStream.OutAllocBytes > 0u &&
                NT_SUCCESS(StreamDmaCacheAcquire(STREAM_DMA_SLOT_OUT_NV12_B, gStream.OutAllocBytes, MmCached, TRUE,
                                                 &gStream.OutNv12BVa, &gStream.OutNv12BPa, &gStream.OutAllocBBytes))) {
                gStream.Pipe3StageEnabled = TRUE;
            }
        }
    }
    if (!NT_SUCCESS(status)) {
        if (synthetic) {
            use_ofe = FALSE;
            use_ipe = FALSE;
            gStream.UseOfe = FALSE;
            gStream.UseIpe = FALSE;
            StreamDestroyIcpHandles();
            {
                const BOOLEAN shut0 = gStream.BootedIcp0ByStream && !gCores[0].HwWedged;
                const BOOLEAN shut1 = gStream.BootedIcp1ByStream && !gCores[1].HwWedged;
                if (shut0 || shut1) {
                    DADA_ISP_BOOT_REPLY dummy;
                    (VOID)ShutdownIcpInternal(CoreMaskFromFlags(shut0, shut1), &dummy);
                    if (shut0) gStream.BootedIcp0ByStream = FALSE;
                    if (shut1) gStream.BootedIcp1ByStream = FALSE;
                }
            }
            if (gStream.BusAcquiredByStream) {
                if (!gCores[0].HwWedged && !gCores[1].HwWedged) {
                    DadaIspIcpBusRelease();
                }
                gStream.BusAcquiredByStream = FALSE;
            }
            if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);
            (VOID)Dada3aSetClosedLoopAwb(&gStream.Ctx3a, 0u);
            if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);
            status = STATUS_SUCCESS;
        } else {
            goto fail;
        }
    }

    if (!synthetic && !raw_only) {
        if (lens->actuator_type != DADA_ACTUATOR_NONE) {
            (VOID)DadaVcmProbeAndInit(in_req.LensId, NULL);
            if (enable_3a && init_vcm_dac != 0u) {
                (VOID)DadaVcmSetPosition(in_req.LensId, init_vcm_dac, NULL);
            }
        }
        if ((in_req.Flags & DADA_ISP_STREAM_FLAG_ENABLE_OIS) != 0u && lens->ois_type != DADA_OIS_NONE) {
            DADA_OIS_STATUS ois_st;
            (VOID)DadaOisInit(in_req.LensId, TRUE, &ois_st);
            gStream.OisMode = ois_st.Mode;
        }
    }

    reply->StreamHandle = gStream.Handle;
    reply->NtStatus = STATUS_SUCCESS;
    reply->LensId = in_req.LensId;
    reply->Panel = (ULONG)lens->panel;
    reply->OrientationDeg = lens->sensor_orientation_deg;
    reply->NativeWidth = native_w;
    reply->NativeHeight = native_h;
    reply->OutputWidth = out_w;
    reply->OutputHeight = out_h;
    reply->OutputStride = out_stride;
    reply->OutputFrameBytes = out_fbytes;
    reply->BayerOrder = mode_info.bayer_order;
    reply->HasAf = gStream.Ctx3a.caps.has_af;
    reply->OisMode = gStream.OisMode;
    reply->ActiveSlotCount = slots;

    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    return STATUS_SUCCESS;

fail:
    StreamTeardownHardwareLocked();
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    reply->NtStatus = status;
    return status;
}

/* Fast L1-cached BT.709/sRGB luma tone curve LUT for linear 10-bit->8-bit OFE NV12 output.
 * Preserves studio black pedestal (Y<=16 -> Y, zero shadow noise boost) and uses highlight-safe
 * smartphone gamma (c=0.025, gamma=0.58, soft highlight ceiling 226 at studio 235) so bright
 * screens/lamps remain readable without glaring white blowout. */
static const UCHAR kDadaSrgbLumaLut[256] = {
      0u,   1u,   2u,   3u,   4u,   5u,   6u,   7u,   8u,   9u,  10u,  11u,  12u,  13u,  14u,  15u,
     16u,  19u,  21u,  24u,  26u,  29u,  31u,  33u,  35u,  37u,  39u,  41u,  42u,  44u,  46u,  48u,
     49u,  51u,  53u,  54u,  56u,  57u,  59u,  60u,  62u,  63u,  64u,  66u,  67u,  69u,  70u,  71u,
     73u,  74u,  75u,  76u,  78u,  79u,  80u,  81u,  83u,  84u,  85u,  86u,  87u,  88u,  90u,  91u,
     92u,  93u,  94u,  95u,  96u,  97u,  98u,  99u, 101u, 102u, 103u, 104u, 105u, 106u, 107u, 108u,
    109u, 110u, 111u, 112u, 113u, 114u, 115u, 116u, 117u, 118u, 119u, 119u, 120u, 121u, 122u, 123u,
    124u, 125u, 126u, 127u, 128u, 129u, 130u, 130u, 131u, 132u, 133u, 134u, 135u, 136u, 137u, 137u,
    138u, 139u, 140u, 141u, 142u, 143u, 143u, 144u, 145u, 146u, 147u, 148u, 148u, 149u, 150u, 151u,
    152u, 152u, 153u, 154u, 155u, 156u, 156u, 157u, 158u, 159u, 160u, 160u, 161u, 162u, 163u, 163u,
    164u, 165u, 166u, 166u, 167u, 168u, 169u, 169u, 170u, 171u, 172u, 172u, 173u, 174u, 175u, 175u,
    176u, 177u, 178u, 178u, 179u, 180u, 180u, 181u, 182u, 183u, 183u, 184u, 185u, 185u, 186u, 187u,
    187u, 188u, 189u, 190u, 190u, 191u, 192u, 192u, 193u, 194u, 194u, 195u, 196u, 196u, 197u, 198u,
    198u, 199u, 200u, 200u, 201u, 202u, 202u, 203u, 204u, 204u, 205u, 206u, 206u, 207u, 208u, 208u,
    209u, 210u, 210u, 211u, 212u, 212u, 213u, 213u, 214u, 215u, 215u, 216u, 217u, 217u, 218u, 219u,
    219u, 220u, 220u, 221u, 222u, 222u, 223u, 224u, 224u, 225u, 225u, 226u, 227u, 228u, 229u, 230u,
    231u, 232u, 233u, 234u, 235u, 236u, 237u, 238u, 239u, 240u, 241u, 242u, 243u, 244u, 245u, 246u
};

/* Fused exact-black-level subtraction + sRGB luma tone curve + gamma-matched chroma restoration +
 * highlight purple-clip suppressor on NV12.
 *
 * 1. Exact Y black pedestal removal: Titan980 OFE MAIN_COLOR_XFORM multiplies 64-DN RAW10 sensor
 *    black (256 in 12-bit) by row 0 of (BT601 * CCM * WB * digital_gain), lifting pure black to
 *    Y_lin = 20..41 (which gamma turned into a milky Y=44..65 gray veil and caused AWB to meter
 *    dark black!). Computing exact y_black from cst_m[0][0..2] restores true studio black Y=16.
 * 2. Gamma-matched chroma restoration: applying sRGB gamma (~^0.45) to Y alone cuts color
 *    saturation by 2x..3x in indoor/midtone scenes. Scaling (Cb-128, Cr-128) via a precomputed
 *    256-entry LUT (tapered down in shadows to avoid chroma noise, capped at 1.75x) restores
 *    rich, natural color while preserving the highlight purple-clip suppressor above ym >= 176. */
static VOID BuildSrgbToneAndChromaLuts(_In_opt_ const DADA_HFI_IQ_3A_CFG *ofe_iq3a,
                                       ULONG eff_gain_q8,
                                       _Out_writes_(256) UCHAR eff_lut[256],
                                       _Out_writes_(256) USHORT uv_scale_q8[256]) {
    /* Compute exact 8-bit linear Y black level produced by OFE MAIN_COLOR_XFORM for 64-DN RAW10 */
    ULONG y_black = 16u;
    if (ofe_iq3a != NULL) {
        int16_t cst_m[3][3];
        DadaHfiComputeOfeColorXformMatrix(ofe_iq3a, cst_m);
        const LONG row0_sum = (LONG)cst_m[0][0] + (LONG)cst_m[0][1] + (LONG)cst_m[0][2];
        if (row0_sum > 0) {
            const LONG y_blk_12 = (row0_sum * 256L + 512L) >> 10;
            ULONG y_blk_8 = (ULONG)((y_blk_12 + 8L) >> 4);
            if (y_blk_8 > 16u) y_black = y_blk_8;
            if (y_black > 80u) y_black = 80u;
        }
    }

    /* Gain-adaptive chroma cap & shadow floor:
     * Keep full 1.75x vivid chroma restoration in bright daylight (<=3x gain), and smoothly
     * taper down to 1.19x at high ISO (>=16x) while suppressing dark-floor chroma speckles. */
    const ULONG gq8 = (eff_gain_q8 >= 256u) ? eff_gain_q8 : 256u;
    ULONG max_cg = 448u;
    if (gq8 >= 4096u) {
        max_cg = 304u;
    } else if (gq8 > 768u) {
        max_cg = 448u - (((gq8 - 768u) * 144u) / (4096u - 768u));
    }
    ULONG floor_cg = 144u;
    if (gq8 >= 2048u) {
        floor_cg = 96u;
    } else if (gq8 > 768u) {
        floor_cg = 144u - (((gq8 - 768u) * 48u) / (2048u - 768u));
    }

    const ULONG span = (235u > y_black) ? (235u - y_black) : 1u;
    for (ULONG i = 0u; i < 256u; i++) {
        if (i <= y_black) {
            eff_lut[i] = (i < 16u) ? (UCHAR)i : 16u;
            uv_scale_q8[i] = (USHORT)floor_cg; /* Suppress dark-floor chroma noise */
        } else if (i >= 235u) {
            eff_lut[i] = kDadaSrgbLumaLut[i];
            uv_scale_q8[i] = 0u;
        } else {
            const ULONG y_net = i - y_black;
            const ULONG y_norm = 16u + ((y_net * 219u + (span >> 1)) / span);
            const UCHAR y_out = kDadaSrgbLumaLut[(y_norm < 256u) ? y_norm : 255u];
            eff_lut[i] = y_out;

            if (i >= 232u) {
                uv_scale_q8[i] = 0u;
            } else if (i >= 200u) {
                uv_scale_q8[i] = (USHORT)((232u - i) * 8u);
            } else if (i >= 176u) {
                uv_scale_q8[i] = 256u;
            } else if (y_net <= 8u) {
                /* Smooth shadow ramp from floor_cg up toward midtone chroma without amplifying dark grain */
                const ULONG ramp_top = (max_cg > 288u) ? 288u : max_cg;
                uv_scale_q8[i] = (USHORT)(floor_cg + ((y_net * (ramp_top - floor_cg)) >> 3));
            } else {
                const ULONG out_net = (y_out > 16u) ? (ULONG)(y_out - 16u) : 0u;
                ULONG luma_ratio_q8 = (out_net * 256u) / y_net;
                if (luma_ratio_q8 < 256u) luma_ratio_q8 = 256u;
                ULONG cg = 256u + (((luma_ratio_q8 - 256u) * 192u) >> 8);
                if (cg > max_cg) cg = max_cg;
                uv_scale_q8[i] = (USHORT)cg;
            }
        }
    }
}

/* Up to 6-core parallel post-processing worker pool (5 persistent kernel worker threads + caller thread).
 * Uses 4 Oryon cores on 1080p and 6 Oryon cores on 4K (SM8750 has 8 all-big Oryon cores) so full
 * 5-tap edge-preserving luma + 5-tap edge-preserving chroma denoise stays locked at 4K60! */
#define DADA_POST_WORKERS 5u

typedef struct _DADA_POST_JOB {
    const UCHAR *SrcVa;
    ULONG        SrcStride;
    PUCHAR       DstVa;
    ULONG        DstStride;
    ULONG        Width;
    ULONG        Height;
    BOOLEAN      InvalidateSrc;
    UCHAR        LumaDenoiseTh;     /* 0=off (bright daylight), 4..16 linear DN edge threshold */
    BOOLEAN      LumaStrong;        /* TRUE at >=4x ISO: 4c+3*(L+R+U+D)>>4 vs gentle 4c+(L+R+U+D)>>3 */
    UCHAR        UvDenoiseTh;       /* 6..22 per-channel chroma edge threshold (5-tap cross bilateral) */
    UCHAR        EffLut[256];
    USHORT       UvScaleQ8[256];
} DADA_POST_JOB;

typedef struct _DADA_POST_POOL {
    BOOLEAN        Initialized;
    volatile LONG  Stop;
    ULONG          ActiveCount;
    PKTHREAD       Threads[DADA_POST_WORKERS];
    KEVENT         StartEvt[DADA_POST_WORKERS];
    KEVENT         DoneEvt[DADA_POST_WORKERS];
    ULONG          BandY0[DADA_POST_WORKERS];
    ULONG          BandY1[DADA_POST_WORKERS];
    DADA_POST_JOB  Job;
} DADA_POST_POOL;

static DADA_POST_POOL gPostPool = {0};

static __forceinline LONG EpPick(LONG c, LONG n, LONG th, ULONG th2) {
    /* Branchless ARM64 CSEL: accept neighbor n iff |n - c| <= th, else keep center c. */
    return ((ULONG)(n - c + th) <= th2) ? n : c;
}

static VOID RunSrgbPostBand(_In_ const DADA_POST_JOB *job, ULONG y_start, ULONG y_end) {
    const ULONG pair_w = job->Width & ~1u;
    const ULONG y0 = y_start & ~1u;
    const ULONG y1 = y_end & ~1u;
    if (y1 <= y0 || pair_w < 2u) return;

    const UCHAR *src_va = job->SrcVa;
    const ULONG src_stride = job->SrcStride;
    PUCHAR dst_va = job->DstVa;
    const ULONG dst_stride = job->DstStride;
    const UCHAR *src_uv_base = src_va + (SIZE_T)src_stride * (SIZE_T)job->Height;
    PUCHAR dst_uv_base = dst_va + (SIZE_T)dst_stride * (SIZE_T)job->Height;
    const UCHAR *eff_lut = job->EffLut;
    const USHORT *uv_scale_q8 = job->UvScaleQ8;
    const LONG y_th = (LONG)job->LumaDenoiseTh;
    const ULONG y_th2 = (ULONG)(y_th * 2);
    const BOOLEAN y_strong = job->LumaStrong;
    const LONG uv_th = (LONG)job->UvDenoiseTh;
    const ULONG uv_th2 = (ULONG)(uv_th * 2);

    /* Step A: Parallel per-band cache invalidation of IPE0 MmCached DMA output */
    if (job->InvalidateSrc) {
        const SIZE_T y_off  = (SIZE_T)y0 * (SIZE_T)src_stride;
        const ULONG  y_len  = (y1 - y0) * src_stride;
        const SIZE_T uv_off = (SIZE_T)(y0 >> 1) * (SIZE_T)src_stride;
        const ULONG  uv_len = ((y1 - y0) >> 1) * src_stride;
        StreamCacheCleanInvalidate((PVOID)(src_va + y_off), y_len);
        StreamCacheCleanInvalidate((PVOID)(src_uv_base + uv_off), uv_len);
    }

    /* Step B: Y plane — pure sequential LUT copy in bright daylight, or branchless 5-tap cross
     * edge-preserving linear-domain denoise + sRGB LUT at >=1.25x ISO. Vertical neighbors are
     * clamped inside [y0, y1 - 1] so parallel bands have zero inter-band cache races! */
    if (y_th == 0 || pair_w < 4u) {
        for (ULONG y = y0; y < y1; y++) {
            const UCHAR *srow = src_va + (SIZE_T)y * (SIZE_T)src_stride;
            PUCHAR drow = dst_va + (SIZE_T)y * (SIZE_T)dst_stride;
            ULONG x = 0u;
            for (; x + 8u <= pair_w; x += 8u) {
                const ULONGLONG packed =
                    ((ULONGLONG)eff_lut[srow[x + 0u]]) |
                    ((ULONGLONG)eff_lut[srow[x + 1u]] << 8) |
                    ((ULONGLONG)eff_lut[srow[x + 2u]] << 16) |
                    ((ULONGLONG)eff_lut[srow[x + 3u]] << 24) |
                    ((ULONGLONG)eff_lut[srow[x + 4u]] << 32) |
                    ((ULONGLONG)eff_lut[srow[x + 5u]] << 40) |
                    ((ULONGLONG)eff_lut[srow[x + 6u]] << 48) |
                    ((ULONGLONG)eff_lut[srow[x + 7u]] << 56);
                *(UNALIGNED ULONGLONG *)(drow + x) = packed;
            }
            for (; x < pair_w; x++) {
                drow[x] = eff_lut[srow[x]];
            }
        }
    } else if (y_strong) {
        for (ULONG y = y0; y < y1; y++) {
            const UCHAR *srow = src_va + (SIZE_T)y * (SIZE_T)src_stride;
            const UCHAR *sup  = (y > y0) ? (srow - (SIZE_T)src_stride) : srow;
            const UCHAR *sdn  = (y + 1u < y1) ? (srow + (SIZE_T)src_stride) : srow;
            PUCHAR drow = dst_va + (SIZE_T)y * (SIZE_T)dst_stride;
            drow[0] = eff_lut[srow[0]];
            const ULONG x_end = pair_w - 1u;
            ULONG x = 1u;
            for (; x + 4u <= x_end; x += 4u) {
                const LONG p0 = (LONG)srow[x - 1u];
                const LONG p1 = (LONG)srow[x + 0u];
                const LONG p2 = (LONG)srow[x + 1u];
                const LONG p3 = (LONG)srow[x + 2u];
                const LONG p4 = (LONG)srow[x + 3u];
                const LONG p5 = (LONG)srow[x + 4u];
                const LONG s0 = EpPick(p1, p0, y_th, y_th2) + EpPick(p1, p2, y_th, y_th2) +
                                EpPick(p1, (LONG)sup[x + 0u], y_th, y_th2) + EpPick(p1, (LONG)sdn[x + 0u], y_th, y_th2);
                const LONG s1 = EpPick(p2, p1, y_th, y_th2) + EpPick(p2, p3, y_th, y_th2) +
                                EpPick(p2, (LONG)sup[x + 1u], y_th, y_th2) + EpPick(p2, (LONG)sdn[x + 1u], y_th, y_th2);
                const LONG s2 = EpPick(p3, p2, y_th, y_th2) + EpPick(p3, p4, y_th, y_th2) +
                                EpPick(p3, (LONG)sup[x + 2u], y_th, y_th2) + EpPick(p3, (LONG)sdn[x + 2u], y_th, y_th2);
                const LONG s3 = EpPick(p4, p3, y_th, y_th2) + EpPick(p4, p5, y_th, y_th2) +
                                EpPick(p4, (LONG)sup[x + 3u], y_th, y_th2) + EpPick(p4, (LONG)sdn[x + 3u], y_th, y_th2);
                const ULONG packed =
                    ((ULONG)eff_lut[(ULONG)((p1 * 4 + s0 * 3 + 8) >> 4)]) |
                    ((ULONG)eff_lut[(ULONG)((p2 * 4 + s1 * 3 + 8) >> 4)] << 8) |
                    ((ULONG)eff_lut[(ULONG)((p3 * 4 + s2 * 3 + 8) >> 4)] << 16) |
                    ((ULONG)eff_lut[(ULONG)((p4 * 4 + s3 * 3 + 8) >> 4)] << 24);
                *(UNALIGNED ULONG *)(drow + x) = packed;
            }
            for (; x < x_end; x++) {
                const LONG c = (LONG)srow[x];
                const LONG s = EpPick(c, (LONG)srow[x - 1u], y_th, y_th2) +
                               EpPick(c, (LONG)srow[x + 1u], y_th, y_th2) +
                               EpPick(c, (LONG)sup[x],       y_th, y_th2) +
                               EpPick(c, (LONG)sdn[x],       y_th, y_th2);
                drow[x] = eff_lut[(ULONG)((c * 4 + s * 3 + 8) >> 4)];
            }
            drow[x_end] = eff_lut[srow[x_end]];
        }
    } else {
        for (ULONG y = y0; y < y1; y++) {
            const UCHAR *srow = src_va + (SIZE_T)y * (SIZE_T)src_stride;
            const UCHAR *sup  = (y > y0) ? (srow - (SIZE_T)src_stride) : srow;
            const UCHAR *sdn  = (y + 1u < y1) ? (srow + (SIZE_T)src_stride) : srow;
            PUCHAR drow = dst_va + (SIZE_T)y * (SIZE_T)dst_stride;
            drow[0] = eff_lut[srow[0]];
            const ULONG x_end = pair_w - 1u;
            ULONG x = 1u;
            for (; x + 4u <= x_end; x += 4u) {
                const LONG p0 = (LONG)srow[x - 1u];
                const LONG p1 = (LONG)srow[x + 0u];
                const LONG p2 = (LONG)srow[x + 1u];
                const LONG p3 = (LONG)srow[x + 2u];
                const LONG p4 = (LONG)srow[x + 3u];
                const LONG p5 = (LONG)srow[x + 4u];
                const LONG s0 = EpPick(p1, p0, y_th, y_th2) + EpPick(p1, p2, y_th, y_th2) +
                                EpPick(p1, (LONG)sup[x + 0u], y_th, y_th2) + EpPick(p1, (LONG)sdn[x + 0u], y_th, y_th2);
                const LONG s1 = EpPick(p2, p1, y_th, y_th2) + EpPick(p2, p3, y_th, y_th2) +
                                EpPick(p2, (LONG)sup[x + 1u], y_th, y_th2) + EpPick(p2, (LONG)sdn[x + 1u], y_th, y_th2);
                const LONG s2 = EpPick(p3, p2, y_th, y_th2) + EpPick(p3, p4, y_th, y_th2) +
                                EpPick(p3, (LONG)sup[x + 2u], y_th, y_th2) + EpPick(p3, (LONG)sdn[x + 2u], y_th, y_th2);
                const LONG s3 = EpPick(p4, p3, y_th, y_th2) + EpPick(p4, p5, y_th, y_th2) +
                                EpPick(p4, (LONG)sup[x + 3u], y_th, y_th2) + EpPick(p4, (LONG)sdn[x + 3u], y_th, y_th2);
                const ULONG packed =
                    ((ULONG)eff_lut[(ULONG)((p1 * 4 + s0 + 4) >> 3)]) |
                    ((ULONG)eff_lut[(ULONG)((p2 * 4 + s1 + 4) >> 3)] << 8) |
                    ((ULONG)eff_lut[(ULONG)((p3 * 4 + s2 + 4) >> 3)] << 16) |
                    ((ULONG)eff_lut[(ULONG)((p4 * 4 + s3 + 4) >> 3)] << 24);
                *(UNALIGNED ULONG *)(drow + x) = packed;
            }
            for (; x < x_end; x++) {
                const LONG c = (LONG)srow[x];
                const LONG s = EpPick(c, (LONG)srow[x - 1u], y_th, y_th2) +
                               EpPick(c, (LONG)srow[x + 1u], y_th, y_th2) +
                               EpPick(c, (LONG)sup[x],       y_th, y_th2) +
                               EpPick(c, (LONG)sdn[x],       y_th, y_th2);
                drow[x] = eff_lut[(ULONG)((c * 4 + s + 4) >> 3)];
            }
            drow[x_end] = eff_lut[srow[x_end]];
        }
    }

    /* Step C: Fast 5-tap cross edge-preserving chroma denoise ((4*c + 3*(L+R+U+D) + 8) >> 4) +
     * gamma-matched chroma restoration + highlight purple-clip suppressor (half the ops of 3x3
     * while crushing indoor green/magenta color blotches with zero color bleed). */
    const ULONG uv_y0 = y0 >> 1;
    const ULONG uv_y1 = y1 >> 1;
    for (ULONG uy = uv_y0; uy < uv_y1; uy++) {
        const UCHAR *srow0 = src_va + (SIZE_T)(uy << 1) * (SIZE_T)src_stride;
        const UCHAR *suv   = src_uv_base + (SIZE_T)uy * (SIZE_T)src_stride;
        const UCHAR *suv_u = (uy > uv_y0) ? (suv - (SIZE_T)src_stride) : suv;
        const UCHAR *suv_d = (uy + 1u < uv_y1) ? (suv + (SIZE_T)src_stride) : suv;
        PUCHAR duv = dst_uv_base + (SIZE_T)uy * (SIZE_T)dst_stride;

        for (ULONG x = 0u; x < pair_w; x += 2u) {
            const ULONG xp = (x >= 2u) ? (x - 2u) : x;
            const ULONG xn = (x + 2u < pair_w) ? (x + 2u) : x;
            const LONG uc = (LONG)suv[x];
            const LONG vc = (LONG)suv[x + 1u];

            LONG u_filt = uc;
            LONG v_filt = vc;
            if (uv_th > 0) {
                const LONG u_cross =
                    EpPick(uc, (LONG)suv[xp],  uv_th, uv_th2) +
                    EpPick(uc, (LONG)suv[xn],  uv_th, uv_th2) +
                    EpPick(uc, (LONG)suv_u[x], uv_th, uv_th2) +
                    EpPick(uc, (LONG)suv_d[x], uv_th, uv_th2);
                u_filt = (uc * 4 + u_cross * 3 + 8) >> 4;

                const LONG v_cross =
                    EpPick(vc, (LONG)suv[xp + 1u],  uv_th, uv_th2) +
                    EpPick(vc, (LONG)suv[xn + 1u],  uv_th, uv_th2) +
                    EpPick(vc, (LONG)suv_u[x + 1u], uv_th, uv_th2) +
                    EpPick(vc, (LONG)suv_d[x + 1u], uv_th, uv_th2);
                v_filt = (vc * 4 + v_cross * 3 + 8) >> 4;
            }

            const LONG du = u_filt - 128;
            const LONG dv = v_filt - 128;
            const ULONG yref = (ULONG)srow0[x];
            LONG cg = (LONG)uv_scale_q8[yref];
            if (yref >= 176u && du > 4 && dv > 4) {
                cg = (yref >= 208u) ? 0 : (LONG)(208u - yref) * 8;
            }
            LONG u2 = 128 + ((du * cg + 128) >> 8);
            LONG v2 = 128 + ((dv * cg + 128) >> 8);
            u2 = (u2 < 16) ? 16 : ((u2 > 240) ? 240 : u2);
            v2 = (v2 < 16) ? 16 : ((v2 > 240) ? 240 : v2);
            duv[x]      = (UCHAR)u2;
            duv[x + 1u] = (UCHAR)v2;
        }
    }
}

static VOID PostWorkerThreadProc(_In_ PVOID Context) {
    const ULONG idx = (ULONG)(ULONG_PTR)Context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    for (;;) {
        KeWaitForSingleObject(&gPostPool.StartEvt[idx], Executive, KernelMode, FALSE, NULL);
        if (InterlockedCompareExchange(&gPostPool.Stop, 0, 0) != 0) {
            break;
        }
        RunSrgbPostBand(&gPostPool.Job, gPostPool.BandY0[idx], gPostPool.BandY1[idx]);
        KeSetEvent(&gPostPool.DoneEvt[idx], IO_NO_INCREMENT, FALSE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DestroyPostWorkers(VOID) {
    if (!gPostPool.Initialized) return;
    InterlockedExchange(&gPostPool.Stop, 1);
    for (ULONG i = 0u; i < gPostPool.ActiveCount; i++) {
        KeSetEvent(&gPostPool.StartEvt[i], IO_NO_INCREMENT, FALSE);
    }
    for (ULONG i = 0u; i < gPostPool.ActiveCount; i++) {
        if (gPostPool.Threads[i]) {
            KeWaitForSingleObject(gPostPool.Threads[i], Executive, KernelMode, FALSE, NULL);
            ObDereferenceObject(gPostPool.Threads[i]);
            gPostPool.Threads[i] = NULL;
        }
    }
    RtlZeroMemory(&gPostPool, sizeof(gPostPool));
}

static VOID EnsurePostWorkers(VOID) {
    if (gPostPool.Initialized) return;
    RtlZeroMemory(&gPostPool, sizeof(gPostPool));
    gPostPool.Initialized = TRUE;
    for (ULONG i = 0u; i < DADA_POST_WORKERS; i++) {
        KeInitializeEvent(&gPostPool.StartEvt[i], SynchronizationEvent, FALSE);
        KeInitializeEvent(&gPostPool.DoneEvt[i], SynchronizationEvent, FALSE);
        HANDLE th = NULL;
        NTSTATUS st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                           PostWorkerThreadProc, (PVOID)(ULONG_PTR)i);
        if (!NT_SUCCESS(st)) {
            DestroyPostWorkers();
            return;
        }
        PKTHREAD tobj = NULL;
        st = ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&tobj, NULL);
        ZwClose(th);
        if (!NT_SUCCESS(st) || !tobj) {
            DestroyPostWorkers();
            return;
        }
        gPostPool.Threads[i] = tobj;
        gPostPool.ActiveCount = i + 1u;
    }
}

/* Fused read-only DMA -> output payload sRGB tone + chroma restoration + highlight desat.
 * Never dirties src_va (IPE0 out_nv12_va), eliminating both the 12.4 MiB RtlCopyMemory AND
 * the 12.4 MiB pre-IPE dc civac cache clean; runs across 4 Oryon cores on >=1080p frames! */
static VOID CopyWithSrgbToneAndHighlightDesat(_In_reads_bytes_(src_stride * height + src_stride * (height / 2u)) const UCHAR *src_va,
                                              ULONG src_stride,
                                              _Out_writes_bytes_(dst_stride * height + dst_stride * (height / 2u)) PUCHAR dst_va,
                                              ULONG dst_stride,
                                              ULONG width, ULONG height,
                                              _In_opt_ const DADA_HFI_IQ_3A_CFG *ofe_iq3a,
                                              ULONG eff_gain_q8,
                                              BOOLEAN invalidate_src) {
    if (!src_va || !dst_va || width < 2u || height < 2u || src_stride < width || dst_stride < width) return;
    const ULONG pair_h = height & ~1u;
    const ULONG gq8 = (eff_gain_q8 >= 256u) ? eff_gain_q8 : 256u;

    /* Compute gain-adaptive edge-preserving denoise thresholds (linear domain before sRGB LUT):
     *  - Bright daylight (<=1.25x): Y denoise OFF (pure detail), light UV chroma clean (th=6).
     *  - Indoor / low-light (1.25x..24x+): Y th scales smoothly 4..16 linear DN, UV th 8..22. */
    UCHAR y_th = 0u;
    if (gq8 > 320u) {
        ULONG t = (gq8 >= 6144u) ? 15u : (4u + (((gq8 - 320u) * 11u) / (6144u - 320u)));
        if (t > 16u) t = 16u;
        y_th = (UCHAR)t;
    }
    UCHAR uv_th = 6u;
    if (gq8 > 320u) {
        ULONG t = (gq8 >= 4096u) ? 22u : (6u + (((gq8 - 320u) * 16u) / (4096u - 320u)));
        if (t > 24u) t = 24u;
        uv_th = (UCHAR)t;
    }

    DADA_POST_JOB *job = &gPostPool.Job;
    job->SrcVa = src_va;
    job->SrcStride = src_stride;
    job->DstVa = dst_va;
    job->DstStride = dst_stride;
    job->Width = width;
    job->Height = height;
    job->InvalidateSrc = invalidate_src;
    job->LumaDenoiseTh = y_th;
    job->LumaStrong = (gq8 >= 1024u) ? TRUE : FALSE;
    job->UvDenoiseTh = uv_th;
    BuildSrgbToneAndChromaLuts(ofe_iq3a, gq8, job->EffLut, job->UvScaleQ8);

    if (width >= 1920u && pair_h >= 1080u) {
        EnsurePostWorkers();
    }
    const ULONG use_workers = (width >= 3840u && gPostPool.ActiveCount >= 5u) ? 5u
                            : ((width >= 1920u && pair_h >= 1080u && gPostPool.ActiveCount >= 3u) ? 3u : 0u);
    if (use_workers > 0u) {
        const ULONG bands = use_workers + 1u;
        const ULONG b0_end = (pair_h / bands) & ~1u;
        ULONG prev_y = b0_end;
        for (ULONG i = 0u; i < use_workers; i++) {
            const ULONG next_y = (i + 1u == use_workers)
                                     ? pair_h
                                     : (((pair_h * (i + 2u)) / bands) & ~1u);
            gPostPool.BandY0[i] = prev_y;
            gPostPool.BandY1[i] = next_y;
            prev_y = next_y;
        }
        KeMemoryBarrier();
        for (ULONG i = 0u; i < use_workers; i++) {
            KeSetEvent(&gPostPool.StartEvt[i], IO_NO_INCREMENT, FALSE);
        }
        RunSrgbPostBand(job, 0u, b0_end);
        for (ULONG i = 0u; i < use_workers; i++) {
            KeWaitForSingleObject(&gPostPool.DoneEvt[i], Executive, KernelMode, FALSE, NULL);
        }
    } else {
        RunSrgbPostBand(job, 0u, pair_h);
    }
}

static VOID ApplySrgbToneAndHighlightDesat(_Inout_updates_bytes_(stride * height + stride * (height / 2u)) PUCHAR nv12_va,
                                           ULONG width, ULONG height, ULONG stride,
                                           _In_opt_ const DADA_HFI_IQ_3A_CFG *ofe_iq3a,
                                           ULONG eff_gain_q8) {
    if (!nv12_va || width < 2u || height < 2u || stride < width) return;
    PUCHAR uv_base = nv12_va + (SIZE_T)stride * (SIZE_T)height;
    const ULONG pair_w = width & ~1u;
    const ULONG pair_h = height & ~1u;

    UCHAR eff_lut[256];
    USHORT uv_scale_q8[256];
    BuildSrgbToneAndChromaLuts(ofe_iq3a, eff_gain_q8, eff_lut, uv_scale_q8);

    /* Pass 1: Fast UV pass (1/4 pixel count, precomputed highlight desat + chroma restoration) */
    for (ULONG y = 0u; y < pair_h; y += 2u) {
        const UCHAR *row0 = nv12_va + (SIZE_T)y * (SIZE_T)stride;
        const UCHAR *row1 = row0 + (SIZE_T)stride;
        PUCHAR uv = uv_base + (SIZE_T)(y >> 1) * (SIZE_T)stride;

        for (ULONG x = 0u; x < pair_w; x += 2u) {
            const UCHAR u0 = uv[x];
            const UCHAR v0 = uv[x + 1u];
            if (u0 == 128u && v0 == 128u) continue;

            const UCHAR y0 = row0[x];
            const UCHAR y1 = row1[x];
            const ULONG yref = (y0 >= y1) ? (ULONG)y0 : (ULONG)y1;
            const LONG du = (LONG)u0 - 128;
            const LONG dv = (LONG)v0 - 128;
            LONG cg = (LONG)uv_scale_q8[yref];
            if (yref >= 176u && du > 4 && dv > 4) {
                cg = (yref >= 208u) ? 0 : (LONG)(208u - yref) * 8;
            }
            if (cg == 0) {
                uv[x]      = 128u;
                uv[x + 1u] = 128u;
            } else if (cg != 256) {
                LONG u2 = 128 + ((du * cg + 128) >> 8);
                LONG v2 = 128 + ((dv * cg + 128) >> 8);
                if (u2 < 16) u2 = 16; else if (u2 > 240) u2 = 240;
                if (v2 < 16) v2 = 16; else if (v2 > 240) v2 = 240;
                uv[x]      = (UCHAR)u2;
                uv[x + 1u] = (UCHAR)v2;
            }
        }
    }

    /* Pass 2: 8x-unrolled sequential Y LUT sweep (peak ARM64 L1 prefetcher throughput) */
    for (ULONG y = 0u; y < pair_h; y++) {
        PUCHAR row = nv12_va + (SIZE_T)y * (SIZE_T)stride;
        ULONG x = 0u;
        for (; x + 8u <= pair_w; x += 8u) {
            row[x + 0u] = eff_lut[row[x + 0u]];
            row[x + 1u] = eff_lut[row[x + 1u]];
            row[x + 2u] = eff_lut[row[x + 2u]];
            row[x + 3u] = eff_lut[row[x + 3u]];
            row[x + 4u] = eff_lut[row[x + 4u]];
            row[x + 5u] = eff_lut[row[x + 5u]];
            row[x + 6u] = eff_lut[row[x + 6u]];
            row[x + 7u] = eff_lut[row[x + 7u]];
        }
        for (; x < pair_w; x++) {
            row[x] = eff_lut[row[x]];
        }
    }
}

static __forceinline LONG ClampU8(LONG v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return v;
}

static BOOLEAN AwbGainsAreNearNeutral(ULONG gain_r_q8, ULONG gain_g_q8, ULONG gain_b_q8) {
    const LONG dr = (LONG)(gain_r_q8 ? gain_r_q8 : 256u) - 256;
    const LONG dg = (LONG)(gain_g_q8 ? gain_g_q8 : 256u) - 256;
    const LONG db = (LONG)(gain_b_q8 ? gain_b_q8 : 256u) - 256;
    /* Skip full-frame CPU chroma sweep when all channels are within ~2% (+/-5 Q8) of unity */
    return (dr >= -5 && dr <= 5 && dg >= -5 && dg <= 5 && db >= -5 && db <= 5) ? TRUE : FALSE;
}

/* Pure-integer, precomputed-matrix NV12 chroma WB pass for 4K60/8K30 throughput (no FP/NEON in kernel mode).
 * Halves Y-plane memory traffic by sampling only even Y rows and replaces per-pixel YUV->RGB->WB->YUV with
 * 6 frame-invariant Q16 BT.601 coefficients + smooth highlight roll-off above y_cap. */
static BOOLEAN FastApplyNv12ChromaAwb(_Inout_updates_bytes_(stride * height + stride * (height / 2u)) PUCHAR nv12_va,
                                      ULONG width, ULONG height, ULONG stride,
                                      ULONG gain_r_q8, ULONG gain_g_q8, ULONG gain_b_q8) {
    if (!nv12_va || width < 2u || height < 2u || stride < width || (width & 1u) != 0u || (height & 1u) != 0u) {
        return FALSE;
    }
    if (AwbGainsAreNearNeutral(gain_r_q8, gain_g_q8, gain_b_q8)) {
        return FALSE;
    }

    LONG gr = (LONG)(gain_r_q8 ? gain_r_q8 : 256u);
    LONG gg = (LONG)(gain_g_q8 ? gain_g_q8 : 256u);
    LONG gb = (LONG)(gain_b_q8 ? gain_b_q8 : 256u);
    if (gr < 64) gr = 64; else if (gr > 1024) gr = 1024;
    if (gg < 64) gg = 64; else if (gg > 1024) gg = 1024;
    if (gb < 64) gb = 64; else if (gb > 1024) gb = 1024;

    const LONG cu_y = -43 * gr - 85 * gg + 128 * gb;
    const LONG cu_u = (85 * 88 * gg + 128 * 454 * gb) >> 8;
    const LONG cu_v = (-43 * 359 * gr + 85 * 183 * gg) >> 8;
    const LONG cv_y = 128 * gr - 107 * gg - 21 * gb;
    const LONG cv_u = (107 * 88 * gg - 21 * 454 * gb) >> 8;
    const LONG cv_v = (128 * 359 * gr + 107 * 183 * gg) >> 8;

    LONG max_g = gr;
    if (gg > max_g) max_g = gg;
    if (gb > max_g) max_g = gb;
    const LONG y_cap = (max_g > 256) ? ((255 * 256) / max_g) : 255;
    const LONG y_roll_q12 = (y_cap < 255) ? (4096 / (255 - y_cap)) : 0;

    const UCHAR *y_plane = nv12_va;
    UCHAR *uv_plane = nv12_va + (SIZE_T)stride * (SIZE_T)height;
    const ULONG uv_h = height >> 1;

    for (ULONG cy = 0u; cy < uv_h; cy++) {
        const UCHAR *y0 = y_plane + (SIZE_T)(cy * 2u) * (SIZE_T)stride;
        UCHAR *uv = uv_plane + (SIZE_T)cy * (SIZE_T)stride;
        for (ULONG x = 0u; x < width; x += 2u) {
            const LONG yy = (LONG)y0[x];
            if (yy < 8) {
                continue;
            }
            const LONG ye = (yy > y_cap) ? (((yy * (255 - yy)) * y_roll_q12) >> 12) : yy;
            const LONG d = (LONG)uv[x] - 128;
            const LONG e = (LONG)uv[x + 1u] - 128;
            const LONG u2 = ((cu_y * ye + cu_u * d + cu_v * e + 32768) >> 16) + 128;
            const LONG v2 = ((cv_y * ye + cv_u * d + cv_v * e + 32768) >> 16) + 128;
            uv[x]      = (UCHAR)ClampU8(u2);
            uv[x + 1u] = (UCHAR)ClampU8(v2);
        }
    }
    return TRUE;
}

NTSTATUS DadaIspStreamFrame(_In_ const DADA_ISP_STREAM_FRAME_REQ *req,
                            _Out_writes_bytes_(out_bytes) PVOID out_buf,
                            _In_ ULONG out_bytes,
                            _Out_ ULONG *out_written) {
    *out_written = 0u;
    if (out_bytes < sizeof(DADA_ISP_STREAM_FRAME_REPLY)) return STATUS_BUFFER_TOO_SMALL;

    const DADA_ISP_STREAM_FRAME_REQ in_req = *req;
    DADA_ISP_STREAM_FRAME_REPLY *reply = (DADA_ISP_STREAM_FRAME_REPLY *)out_buf;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->StreamHandle = in_req.StreamHandle;

    /* Serialize frame execution across parallel KMDF dispatch threads */
    if (gStreamFrameLock != NULL) WdfWaitLockAcquire(gStreamFrameLock, NULL);

    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    if (!gStream.Active || gStream.Closing || gStream.Handle != in_req.StreamHandle) {
        if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
        if (gStreamFrameLock != NULL) WdfWaitLockRelease(gStreamFrameLock);
        reply->NtStatus = STATUS_INVALID_HANDLE;
        *out_written = sizeof(*reply);
        return STATUS_INVALID_HANDLE;
    }
    InterlockedIncrement(&gStream.InFlightFrames);
    const ULONG lens_id = gStream.LensId;
    const ULONG native_w = gStream.NativeWidth;
    const ULONG native_h = gStream.NativeHeight;
    const ULONG native_stride = gStream.NativeStride;
    const ULONG raw_bytes = gStream.RawFrameBytes;
    const ULONG out_w = gStream.OutputWidth;
    const ULONG out_h = gStream.OutputHeight;
    const ULONG out_stride = gStream.OutputStride;
    const ULONG out_fbytes = gStream.OutputFrameBytes;
    const ULONG timeout_ms = (in_req.TimeoutMs >= 50u && in_req.TimeoutMs <= 10000u)
                                 ? in_req.TimeoutMs : gStream.TimeoutMs;
    const BOOLEAN synthetic = gStream.Synthetic;
    const BOOLEAN raw_only = (gStream.Flags & DADA_ISP_STREAM_FLAG_RAW_ONLY) != 0u;
    const BOOLEAN gray_l8 = gStream.GrayL8;
    const BOOLEAN use_ofe = gStream.UseOfe;
    const BOOLEAN use_ipe = gStream.UseIpe;
    const BOOLEAN enable_3a = gStream.Enable3a;
    const BOOLEAN flash_sync = gStream.FlashSync;
    /* A FLASH_SYNC stream strobes on its first frame.  A frame carrying the 0x80
     * bit forces another strobe, but only while the stream itself is FLASH_SYNC:
     * without the stream flag the LED would fire on every flagged frame. */
    const BOOLEAN flash_trigger = flash_sync &&
                                  (!gStream.FlashTriggered ||
                                   (in_req.Flags & DADA_ISP_STREAM_FLAG_FLASH_SYNC) != 0u);
    const BOOLEAN is_fallback = gStream.IsFallback;
    const ULONG ois_mode = gStream.OisMode;
    DADA_SENSOR_STREAM *sensor_stream = gStream.SensorStream;
    PUCHAR raw_synth_va = gStream.RawSynthVa;
    ULONGLONG raw_synth_pa = gStream.RawSynthPa;
    const PUCHAR mid_nv12_va = gStream.MidNv12Va;
    const ULONGLONG mid_nv12_pa = gStream.MidNv12Pa;
    const ULONG mid_nv12_stride = gStream.MidNv12Stride ? gStream.MidNv12Stride : native_w;
    const MEMORY_CACHING_TYPE mid_cache = gStream.MidNv12Caching;
    const PUCHAR out_nv12_va = gStream.OutNv12Va;
    const ULONGLONG out_nv12_pa = gStream.OutNv12Pa;
    const PUCHAR out_nv12_b_va = gStream.OutNv12BVa;
    const ULONGLONG out_nv12_b_pa = gStream.OutNv12BPa;
    const ULONG out_nv12_stride = gStream.OutNv12Stride ? gStream.OutNv12Stride : out_w;
    const ULONG out_alloc = gStream.OutAllocBytes;
    const MEMORY_CACHING_TYPE out_cache = gStream.OutNv12Caching;
    const ULONG nv12_alloc = gStream.Nv12AllocBytes;
    const ULONGLONG cdm_pa = gStream.CdmPa;
    const ULONG cdm_bytes = gStream.CdmAllocBytes ? gStream.CdmAllocBytes : DADA_ISP_CDM_BUF_BYTES;
    const ULONGLONG ipe_cdm_pa = gStream.IpeCdmPa ? gStream.IpeCdmPa : cdm_pa;
    const ULONGLONG mid_nv12_b_pa = gStream.MidNv12BPa;
    const BOOLEAN use_pipeline = gStream.PipelineEnabled && !flash_trigger &&
                                 mid_nv12_b_pa != 0ULL && gStream.IpeCdmPa != 0ULL;
    const BOOLEAN use_pipe3 = use_pipeline && gStream.Pipe3StageEnabled &&
                              out_nv12_b_va != NULL && out_nv12_b_pa != 0ULL &&
                              (!(in_req.Flags & 1u) && out_bytes >= sizeof(*reply) + out_fbytes);
    const ULONGLONG ipe_scratch_pa = gStream.IpeScratchPa;
    const ULONG frame_idx = gStream.FramesDelivered;
    const ULONG requested_fps = gStream.RequestedFps;
    DADA_3A_OUTPUT a3_snap;
    DADA_3A_HW_IQ_PARAMS iq_snap;
    DADA_HFI_IQ_3A_CFG hfi_iq;
    RtlZeroMemory(&a3_snap, sizeof(a3_snap));
    RtlZeroMemory(&iq_snap, sizeof(iq_snap));
    RtlZeroMemory(&hfi_iq, sizeof(hfi_iq));
    if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);
    a3_snap = gStream.Ctx3a.out;
    (VOID)Dada3aBuildHwIqParams(&gStream.Ctx3a, &iq_snap);
    BuildHfiIq3aFromParams(&iq_snap, &hfi_iq);
    if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);
    if (flash_trigger) {
        gStream.FlashTriggered = TRUE;
    }
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);

    NTSTATUS status = STATUS_SUCCESS;
    DADA_SENSOR_FRAME_INFO sframe;
    RtlZeroMemory(&sframe, sizeof(sframe));
    PUCHAR raw_src_va = raw_synth_va;
    ULONGLONG raw_src_pa = raw_synth_pa;
    BOOLEAN flash_synced = FALSE;

    /* Step 1 + Step 2: Acquire RAW10 & run HW OFE (ICP1) + HW IPE0 (ICP0).
     * When use_pipeline is TRUE (60fps video with >=3 sensor ring slots), ICP1 (OFE Frame N+1)
     * runs concurrently in hardware alongside ICP0 (IPE0 Frame N) + CPU post/3A (Frame N),
     * cutting steady-state 4K60 frame time from (OFE + IPE0 + Post) down to max(OFE, IPE0 + Post)! */
    const ULONGLONG t_step0 = KeQueryInterruptTime();
    ULONGLONG t_after_poll = t_step0;
    ULONGLONG t_after_ofe = t_step0;
    ULONGLONG t_after_ipe = t_step0;
    ULONGLONG t_after_post = t_step0;
    ULONGLONG t_after_3a = t_step0;
    PUCHAR final_va = raw_src_va;
    ULONG final_w = native_w;
    ULONG final_h = native_h;
    ULONG final_stride = mid_nv12_stride;
    BOOLEAN ofe_ran = FALSE;
    BOOLEAN ipe_ran = FALSE;
    BOOLEAN awb_applied = FALSE;
    BOOLEAN payload_copied = FALSE;
    BOOLEAN need_post_invalidate = FALSE;
    ULONG post_invalidate_bytes = 0u;
    const BOOLEAN want_payload = (!(in_req.Flags & 1u) && out_bytes >= sizeof(*reply) + out_fbytes);
    DADA_HFI_IQ_3A_CFG frame_iq = hfi_iq;
    BOOLEAN frame_has_iq = (!synthetic && !gray_l8 && enable_3a);

    if (use_pipe3) {
        /* Full 3-stage pipeline: ICP1(OFE N+2) || ICP0(IPE0 N+1) || 4-Core Oryon CPU Post(N).
         * Steady-state frame time drops from (IPE0 + Post) = 19.7 ms to max(OFE, IPE0, Post) ~ 12 ms -> locked 4K60! */
        const ULONG out_clean_bytes = ((out_nv12_stride * out_h + (out_nv12_stride * (out_h / 2u)) + 0xFFFu) & ~0xFFFu);
        const ULONG out_clean = (out_clean_bytes > 0u && out_clean_bytes < out_alloc) ? out_clean_bytes : out_alloc;
        ULONG cur_out_idx = 0u;
        ULONG free_mid_idx = 0u;

        if (!gStream.PipeIpeInFlight) {
            /* Prime Frame 0: Poll(0) -> OFE(0)->Mid[0] -> IPE0(0)->Out[0] while priming OFE(1)->Mid[1] */
            reply->Step = 1u;
            status = DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &sframe);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            reply->SensorPackets = sframe.Packets;
            reply->PairedMatch = sframe.PairedMatch;
            reply->Step = 2u;
            status = StreamOfeRunFrame(frame_idx, native_w, native_h, sframe.FramePa, mid_nv12_pa,
                                       cdm_pa, cdm_bytes, frame_has_iq ? &frame_iq : NULL, timeout_ms);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            status = StreamIpeSubmitFrame(frame_idx, native_w, native_h, out_w, out_h,
                                          mid_nv12_pa, out_nv12_pa, ipe_cdm_pa, cdm_bytes, ipe_scratch_pa, &frame_iq);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            if (!gStream.Closing) {
                DADA_SENSOR_FRAME_INFO sf1;
                if (NT_SUCCESS(DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &sf1))) {
                    const DADA_HFI_IQ_3A_CFG *iq1 = enable_3a ? &hfi_iq : NULL;
                    if (NT_SUCCESS(StreamOfeSubmitFrame(frame_idx + 1u, native_w, native_h,
                                                        sf1.FramePa, mid_nv12_b_pa, cdm_pa, cdm_bytes, iq1))) {
                        gStream.PipeOfeInFlight = TRUE;
                        gStream.PipeOfeMidIdx = 1u;
                        gStream.PipeOfeRawPa = sf1.FramePa;
                        gStream.PipeOfePackets = sf1.Packets;
                        gStream.PipeOfePairedMatch = sf1.PairedMatch;
                        gStream.PipeOfeHasIq = (iq1 != NULL);
                        if (iq1) gStream.PipeOfeIq = *iq1;
                    }
                }
            }
            status = StreamIpeWaitFrame(native_w, native_h, out_w, out_h, timeout_ms);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            cur_out_idx = 0u;
            free_mid_idx = 0u;
            t_after_ofe = KeQueryInterruptTime();
        } else {
            /* Steady state: wait for IPE0(N) already in-flight on ICP0 (already overlapped with Frame N-1 post!) */
            reply->Step = 2u;
            cur_out_idx = gStream.PipeIpeOutIdx;
            free_mid_idx = gStream.PipeIpeMidIdx;
            status = StreamIpeWaitFrame(native_w, native_h, out_w, out_h, timeout_ms);
            gStream.PipeIpeInFlight = FALSE;
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            reply->SensorPackets = gStream.PipeIpePackets;
            reply->PairedMatch = gStream.PipeIpePairedMatch;
            frame_has_iq = gStream.PipeIpeHasIq;
            if (frame_has_iq) frame_iq = gStream.PipeIpeIq;
            t_after_ofe = KeQueryInterruptTime();
        }

        /* Kick off IPE0(N+1) -> Out[cur_out^1] and OFE(N+2) -> Mid[free_mid] BEFORE CPU runs Post(N) on Out[cur_out]! */
        if (!gStream.Closing) {
            const ULONGLONG t_p0 = KeQueryInterruptTime();
            if (gStream.PipeOfeInFlight) {
                const ULONG next_mid = gStream.PipeOfeMidIdx;
                const ULONGLONG next_mid_pa = (next_mid == 1u) ? mid_nv12_b_pa : mid_nv12_pa;
                const ULONG next_out = cur_out_idx ^ 1u;
                const ULONGLONG next_out_pa = (next_out == 1u) ? out_nv12_b_pa : out_nv12_pa;
                NTSTATUS ofe_st = StreamOfeWaitFrame(native_w, native_h, gStream.PipeOfeRawPa, next_mid_pa, timeout_ms);
                gStream.PipeOfeInFlight = FALSE;
                if (NT_SUCCESS(ofe_st)) {
                    DADA_HFI_IQ_3A_CFG next_ipe_iq = gStream.PipeOfeHasIq ? gStream.PipeOfeIq : hfi_iq;
                    if (NT_SUCCESS(StreamIpeSubmitFrame(frame_idx + 1u, native_w, native_h, out_w, out_h,
                                                        next_mid_pa, next_out_pa, ipe_cdm_pa, cdm_bytes,
                                                        ipe_scratch_pa, &next_ipe_iq))) {
                        gStream.PipeIpeInFlight = TRUE;
                        gStream.PipeIpeOutIdx = next_out;
                        gStream.PipeIpeMidIdx = next_mid;
                        gStream.PipeIpePackets = gStream.PipeOfePackets;
                        gStream.PipeIpePairedMatch = gStream.PipeOfePairedMatch;
                        gStream.PipeIpeHasIq = gStream.PipeOfeHasIq;
                        gStream.PipeIpeIq = next_ipe_iq;
                        free_mid_idx = next_mid ^ 1u;
                    }
                }
            }
            /* Poll Sensor N+2 & submit OFE(N+2) -> Mid[free_mid_idx] concurrently with IPE0(N+1) + CPU Post(N)! */
            if (!gStream.PipeOfeInFlight) {
                DADA_SENSOR_FRAME_INFO next_sf;
                if (NT_SUCCESS(DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &next_sf))) {
                    const ULONGLONG free_mid_pa = (free_mid_idx == 1u) ? mid_nv12_b_pa : mid_nv12_pa;
                    const DADA_HFI_IQ_3A_CFG *next_iq = enable_3a ? &hfi_iq : NULL;
                    if (NT_SUCCESS(StreamOfeSubmitFrame(frame_idx + 2u, native_w, native_h,
                                                        next_sf.FramePa, free_mid_pa, cdm_pa, cdm_bytes, next_iq))) {
                        gStream.PipeOfeInFlight = TRUE;
                        gStream.PipeOfeMidIdx = free_mid_idx;
                        gStream.PipeOfeRawPa = next_sf.FramePa;
                        gStream.PipeOfePackets = next_sf.Packets;
                        gStream.PipeOfePairedMatch = next_sf.PairedMatch;
                        gStream.PipeOfeHasIq = (next_iq != NULL);
                        if (next_iq) gStream.PipeOfeIq = *next_iq;
                    }
                }
            }
            t_after_poll = t_step0 + (KeQueryInterruptTime() - t_p0);
        }

        ofe_ran = TRUE;
        ipe_ran = TRUE;
        if (frame_has_iq) awb_applied = TRUE;
        final_va = (cur_out_idx == 1u) ? out_nv12_b_va : out_nv12_va;
        final_w = out_w;
        final_h = out_h;
        final_stride = out_nv12_stride;
        t_after_ipe = KeQueryInterruptTime();
        if (out_cache == MmCached) {
            need_post_invalidate = TRUE;
            post_invalidate_bytes = out_clean;
        }
    } else if (use_pipeline) {
        const ULONG out_clean_bytes = ((out_nv12_stride * out_h + (out_nv12_stride * (out_h / 2u)) + 0xFFFu) & ~0xFFFu);
        const ULONG out_clean = (out_clean_bytes > 0u && out_clean_bytes < out_alloc) ? out_clean_bytes : out_alloc;
        ULONG cur_mid_idx = 0u;
        reply->Step = 1u;
        if (!gStream.PipeOfeInFlight) {
            /* Prime pipeline on Frame 0: poll sensor -> run OFE(0) into Mid[0] */
            status = DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &sframe);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            t_after_poll = KeQueryInterruptTime();
            reply->SensorPackets = sframe.Packets;
            reply->PairedMatch = sframe.PairedMatch;
            reply->Step = 2u;
            status = StreamOfeRunFrame(frame_idx, native_w, native_h, sframe.FramePa, mid_nv12_pa,
                                       cdm_pa, cdm_bytes, frame_has_iq ? &frame_iq : NULL, timeout_ms);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            cur_mid_idx = 0u;
            t_after_ofe = KeQueryInterruptTime();
        } else {
            /* Steady state: wait for OFE(N) already in-flight on ICP1 (usually 0us!) */
            cur_mid_idx = gStream.PipeOfeMidIdx;
            const ULONGLONG wait_mid_pa = (cur_mid_idx == 1u) ? mid_nv12_b_pa : mid_nv12_pa;
            reply->Step = 2u;
            status = StreamOfeWaitFrame(native_w, native_h, gStream.PipeOfeRawPa, wait_mid_pa, timeout_ms);
            gStream.PipeOfeInFlight = FALSE;
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            reply->SensorPackets = gStream.PipeOfePackets;
            reply->PairedMatch = gStream.PipeOfePairedMatch;
            frame_has_iq = gStream.PipeOfeHasIq;
            if (frame_has_iq) frame_iq = gStream.PipeOfeIq;
            t_after_ofe = KeQueryInterruptTime();
            t_after_poll = t_step0;
        }
        ofe_ran = TRUE;
        if (frame_has_iq) awb_applied = TRUE;

        const ULONGLONG cur_mid_pa = (cur_mid_idx == 1u) ? mid_nv12_b_pa : mid_nv12_pa;
        if (out_cache == MmCached && gStream.OutNv12Dirty) {
            StreamCacheCleanInvalidate(out_nv12_va, out_clean);
            gStream.OutNv12Dirty = FALSE;
        }
        /* Submit IPE0(Frame N) ASYNC on ICP0 */
        status = StreamIpeSubmitFrame(frame_idx, native_w, native_h, out_w, out_h,
                                      cur_mid_pa, out_nv12_pa, ipe_cdm_pa, cdm_bytes, ipe_scratch_pa, &frame_iq);
        if (!NT_SUCCESS(status)) {
            InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
            goto done;
        }

        /* Overlap Sensor Poll(N+1) + OFE(N+1) on ICP1 while IPE0(N) runs on ICP0! */
        if (!gStream.Closing) {
            const ULONGLONG t_p0 = KeQueryInterruptTime();
            DADA_SENSOR_FRAME_INFO next_sf;
            if (NT_SUCCESS(DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &next_sf))) {
                const ULONG next_mid = cur_mid_idx ^ 1u;
                const ULONGLONG next_mid_pa = (next_mid == 1u) ? mid_nv12_b_pa : mid_nv12_pa;
                const DADA_HFI_IQ_3A_CFG *next_iq = enable_3a ? &hfi_iq : NULL;
                if (NT_SUCCESS(StreamOfeSubmitFrame(frame_idx + 1u, native_w, native_h,
                                                    next_sf.FramePa, next_mid_pa, cdm_pa, cdm_bytes, next_iq))) {
                    gStream.PipeOfeInFlight = TRUE;
                    gStream.PipeOfeMidIdx = next_mid;
                    gStream.PipeOfeRawPa = next_sf.FramePa;
                    gStream.PipeOfePackets = next_sf.Packets;
                    gStream.PipeOfePairedMatch = next_sf.PairedMatch;
                    gStream.PipeOfeHasIq = (next_iq != NULL);
                    if (next_iq) gStream.PipeOfeIq = *next_iq;
                }
            }
            /* Account overlap poll time separately */
            t_after_poll = t_step0 + (KeQueryInterruptTime() - t_p0);
        }

        /* Wait for IPE0(Frame N) ACK on ICP0 */
        status = StreamIpeWaitFrame(native_w, native_h, out_w, out_h, timeout_ms);
        if (!NT_SUCCESS(status)) {
            InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
            goto done;
        }
        ipe_ran = TRUE;
        final_va = out_nv12_va;
        final_w = out_w;
        final_h = out_h;
        final_stride = out_nv12_stride;
        t_after_ipe = KeQueryInterruptTime();
        if (out_cache == MmCached) {
            need_post_invalidate = TRUE;
            post_invalidate_bytes = out_clean;
        }
    } else {
        reply->Step = 1u;
        if (!synthetic) {
            BOOLEAN flash_active = FALSE;
            ULONGLONG t_flash_on = 0ULL;
            if (flash_trigger && !raw_only) {
                DADA_FLASH_REQ freq;
                RtlZeroMemory(&freq, sizeof(freq));
                freq.Mode = DADA_FLASH_MODE_FLASH;
                freq.ChannelMask = 0x03u;
                freq.CurrentMa = 500u;
                freq.DurationMs = 300u;
                if (NT_SUCCESS(DadaFlashSet(&freq, NULL))) {
                    flash_active = TRUE;
                    flash_synced = TRUE;
                    t_flash_on = KeQueryInterruptTime();
                }
            }
            status = DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &sframe);
            if (NT_SUCCESS(status) && flash_active) {
                /* If EOF arrived <20 ms after strobe enable, advance one frame so capture overlaps active flash illumination */
                if ((KeQueryInterruptTime() - t_flash_on) < 200000ULL) {
                    DADA_SENSOR_FRAME_INFO next_frame;
                    if (NT_SUCCESS(DadaSensorStreamPollFrame(sensor_stream, timeout_ms, &next_frame))) {
                        sframe = next_frame;
                    }
                }
            }
            if (flash_active) {
                (VOID)DadaFlashForceOff();
                flash_active = FALSE;
            }
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            raw_src_va = sframe.FrameVa;
            raw_src_pa = sframe.FramePa;
            reply->SensorPackets = sframe.Packets;
            reply->PairedMatch = sframe.PairedMatch;
        } else if (raw_only) {
            GenerateSyntheticPattern(frame_idx, &a3_snap, TRUE, out_nv12_va, native_w, native_h, native_stride);
            gStream.OutNv12Dirty = TRUE;
            raw_src_va = out_nv12_va;
        } else if (use_ofe) {
            GenerateSyntheticPattern(frame_idx, &a3_snap, TRUE, raw_synth_va, native_w, native_h, native_stride);
            StreamCacheCleanInvalidate(raw_synth_va, gStream.RawAllocBytes);
        } else {
            GenerateSyntheticPattern(frame_idx, &a3_snap, FALSE, mid_nv12_va, native_w, native_h, mid_nv12_stride);
        }
        t_after_poll = KeQueryInterruptTime();
        t_after_ofe = t_after_poll;
        t_after_ipe = t_after_poll;
        t_after_post = t_after_poll;
        t_after_3a = t_after_poll;

        /* Step 2: Run HW OFE (RAW10 -> NV12) + HW IPE0 (strict HW ISP; no SW demosaic fallback on live streams) */
        reply->Step = 2u;
        final_va = raw_src_va;
        if (!raw_only) {
            if (!synthetic && (!use_ofe || !use_ipe)) {
                status = STATUS_INVALID_DEVICE_STATE;
                InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                goto done;
            }
            const ULONG mid_clean_bytes = ((mid_nv12_stride * native_h + (mid_nv12_stride * (native_h / 2u)) + 0xFFFu) & ~0xFFFu);
            const ULONG out_clean_bytes = ((out_nv12_stride * out_h + (out_nv12_stride * (out_h / 2u)) + 0xFFFu) & ~0xFFFu);
            const ULONG mid_clean = (mid_clean_bytes > 0u && mid_clean_bytes < nv12_alloc) ? mid_clean_bytes : nv12_alloc;
            const ULONG out_clean = (out_clean_bytes > 0u && out_clean_bytes < out_alloc) ? out_clean_bytes : out_alloc;
            if (use_ofe) {
                /* Only clean-invalidate mid_nv12_va when CPU will read it (no IPE0); in OFE->IPE0
                 * hardware pipeline, CPU never touches mid_nv12_va after StreamDmaCacheAcquire! */
                if (mid_cache == MmCached && !use_ipe) {
                    StreamCacheCleanInvalidate(mid_nv12_va, mid_clean);
                }
                const DADA_HFI_IQ_3A_CFG *ofe_iq3a = frame_has_iq ? &frame_iq : NULL;
                status = StreamOfeRunFrame(frame_idx, native_w, native_h, raw_src_pa, mid_nv12_pa, cdm_pa, cdm_bytes, ofe_iq3a, timeout_ms);
                if (!NT_SUCCESS(status)) {
                    InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                    goto done;
                }
                ofe_ran = TRUE;
                if (ofe_iq3a != NULL) {
                    /* Titan980 OFE MAIN_COLOR_XFORM already applied 12-bit hardware WB + 3x3 CCM */
                    awb_applied = TRUE;
                }
            } else if (use_ipe && mid_cache == MmCached) {
                StreamCacheClean(mid_nv12_va, mid_clean);
            }
            t_after_ofe = KeQueryInterruptTime();
            final_va = mid_nv12_va;
            if (use_ipe) {
                if (out_cache == MmCached && gStream.OutNv12Dirty) {
                    StreamCacheCleanInvalidate(out_nv12_va, out_clean);
                    gStream.OutNv12Dirty = FALSE;
                }
                status = StreamIpeRunFrame(frame_idx, native_w, native_h, out_w, out_h,
                                           mid_nv12_pa, out_nv12_pa, ipe_cdm_pa, cdm_bytes, ipe_scratch_pa, &frame_iq, timeout_ms);
                if (!NT_SUCCESS(status)) {
                    InterlockedIncrement((volatile LONG *)&gStream.DroppedFrames);
                    goto done;
                }
                ipe_ran = TRUE;
                final_va = out_nv12_va;
                final_w = out_w;
                final_h = out_h;
                final_stride = out_nv12_stride;
                t_after_ipe = KeQueryInterruptTime();
                if (out_cache == MmCached) {
                    need_post_invalidate = TRUE;
                    post_invalidate_bytes = out_clean;
                }
            } else {
                t_after_ipe = t_after_ofe;
                if (use_ofe && mid_cache == MmCached) {
                    need_post_invalidate = TRUE;
                    post_invalidate_bytes = mid_clean;
                }
            }
        }
    }

    if (!raw_only) {
        const ULONG base_gain_q8 = (enable_3a && a3_snap.gain_q8 >= 256u) ? a3_snap.gain_q8 : 512u;
        const ULONG dig_gain_q8  = (frame_has_iq && frame_iq.digital_gain_q8 > 256u) ? frame_iq.digital_gain_q8 : 256u;
        const ULONG eff_gain_q8  = (ULONG)(((ULONGLONG)base_gain_q8 * (ULONGLONG)dig_gain_q8) >> 8);
        const BOOLEAN need_sw_awb = (!gray_l8 && enable_3a && !awb_applied && (ipe_ran || ofe_ran));
        const BOOLEAN can_fuse_srgb = want_payload && !synthetic && !gray_l8 && !need_sw_awb &&
                                      (ofe_ran || ipe_ran) && final_w == out_w && final_h == out_h;
        if (can_fuse_srgb) {
            PUCHAR dst = (PUCHAR)out_buf + sizeof(*reply);
            CopyWithSrgbToneAndHighlightDesat(final_va, final_stride, dst, out_stride,
                                              out_w, out_h, frame_has_iq ? &frame_iq : NULL,
                                              eff_gain_q8, need_post_invalidate);
            final_va = dst;
            final_stride = out_stride;
            payload_copied = TRUE;
        } else {
            if (need_post_invalidate) {
                StreamCacheCleanInvalidate(final_va, post_invalidate_bytes);
            }
            if (need_sw_awb) {
                if (FastApplyNv12ChromaAwb(final_va, final_w, final_h, final_stride,
                                           frame_iq.gain_r_q8, frame_iq.gain_g_q8, frame_iq.gain_b_q8)) {
                    awb_applied = TRUE;
                    if (final_va == out_nv12_va) gStream.OutNv12Dirty = TRUE;
                }
            }
            if (!synthetic && !gray_l8 && (ofe_ran || ipe_ran)) {
                ApplySrgbToneAndHighlightDesat(final_va, final_w, final_h, final_stride,
                                               frame_has_iq ? &frame_iq : NULL, eff_gain_q8);
                if (final_va == out_nv12_va) gStream.OutNv12Dirty = TRUE;
            }
        }
        KeMemoryBarrier();
        t_after_post = KeQueryInterruptTime();

        /* Step 3: Per-frame zero-heap 3A stats + decoupled AE/AWB and AF update.
         * - AeHoldoffFrames holds off AE/AWB after exposure writes (zero closed-loop flicker),
         *   while allowing active AF scans (COARSE/FINE) to advance at full frame rate!
         * - AfHoldoffFrames accounts for 2-stage 30fps pipeline latency (OFE N+1 already in flight)
         *   so StepAf measures strictly settled frames at the exact commanded VCM DAC (zero phase lag). */
        reply->Step = 3u;
        if (enable_3a) {
            const BOOLEAN pending_3a_dirty = (gPending3aSet[lens_id] && gStream.Applied3aGen != gPending3aGen[lens_id]);
            BOOLEAN holdoff_ae = FALSE;
            if (gStream.AeHoldoffFrames > 0u && !pending_3a_dirty && gStream.Last3aValid) {
                gStream.AeHoldoffFrames--;
                holdoff_ae = TRUE;
            }
            BOOLEAN holdoff_af = FALSE;
            if (gStream.AfHoldoffFrames > 0u && !pending_3a_dirty && gStream.Last3aValid) {
                gStream.AfHoldoffFrames--;
                holdoff_af = TRUE;
            }
            const BOOLEAN cadence_ok = (requested_fps < 45u || frame_idx < 4u ||
                                        (frame_idx & 1u) == 0u || !gStream.Last3aValid ||
                                        pending_3a_dirty);
            const BOOLEAN af_active_scan = (lens_id == DADA_LENS_TELE3X) &&
                                           (!gStream.Last3aValid ||
                                            gStream.Last3aOut.af_state == DADA_AF_STATE_COARSE_SCAN ||
                                            gStream.Last3aOut.af_state == DADA_AF_STATE_FINE_SCAN);
            /* On Wide 60fps, AK7316 uses software micro-stepping (20 DAC/ms); pace AF steps so
             * smooth silent ramping never stalls 4K60/1080p60 frame cadence. */
            const BOOLEAN wide_60_af_pace = (lens_id == DADA_LENS_WIDE && requested_fps >= 45u &&
                                             frame_idx >= 4u && (frame_idx & 3u) != 0u && !pending_3a_dirty);
            const BOOLEAN run_ae_awb = cadence_ok && !holdoff_ae;
            const BOOLEAN run_af     = cadence_ok && !holdoff_af && !wide_60_af_pace && (run_ae_awb || af_active_scan);
            const BOOLEAN run_3a_now = run_ae_awb || run_af;
            DADA_3A_STATS stats;
            DADA_3A_OUTPUT a3_out;
            RtlZeroMemory(&stats, sizeof(stats));
            RtlZeroMemory(&a3_out, sizeof(a3_out));
            if (run_3a_now) {
                const ULONG step_flags =
                    (run_ae_awb ? 0u : DADA_3A_STEP_HOLDOFF_AE_AWB) |
                    (run_af     ? 0u : DADA_3A_STEP_HOLDOFF_AF);
                if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
                if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);
                if (gStream.Active && !gStream.Closing && gStream.Ctx3a.initialized) {
                    if (gPending3aSet[lens_id] && gStream.Applied3aGen != gPending3aGen[lens_id]) {
                        (VOID)Dada3aSetManual(&gStream.Ctx3a, &gPending3a[lens_id]);
                        gPending3a[lens_id].af_trigger = 0u;
                        gStream.Applied3aGen = gPending3aGen[lens_id];
                    }
                    const UCHAR sat_thresh = (UCHAR)((gStream.Ctx3a.caps.awb_sat_thresh >= 180u &&
                                                      gStream.Ctx3a.caps.awb_sat_thresh <= 250u)
                                                     ? gStream.Ctx3a.caps.awb_sat_thresh : 196u);
                    if (gray_l8) {
                        (VOID)Dada3aAnalyzeLuma(final_va, final_stride, final_w, final_h, sat_thresh, &stats);
                    } else {
                        (VOID)Dada3aAnalyzeNv12(final_va, final_stride, final_va + (SIZE_T)final_stride * (SIZE_T)final_h,
                                                final_stride, final_w, final_h, sat_thresh, &stats);
                    }
                    (VOID)Dada3aStepEx(&gStream.Ctx3a, &stats, step_flags, &a3_out);
                    gStream.Last3aStats = stats;
                    gStream.Last3aOut = a3_out;
                    gStream.Last3aValid = TRUE;
                    gLast3aLumaQ8[lens_id] = stats.mean_luma_q8;
                    gLast3aSharpness[lens_id] = stats.center_sharpness;
                    if (!synthetic && !gray_l8 && stats.valid_pixels > 0u) {
                        gLast3aState[lens_id].Valid = TRUE;
                        gLast3aState[lens_id].ExpLines = a3_out.exp_lines;
                        gLast3aState[lens_id].GainQ8 = a3_out.gain_q8;
                        gLast3aState[lens_id].GainRQ8 = a3_out.gain_r_q8;
                        gLast3aState[lens_id].GainGQ8 = a3_out.gain_g_q8;
                        gLast3aState[lens_id].GainBQ8 = a3_out.gain_b_q8;
                        gLast3aState[lens_id].VcmDac = a3_out.vcm_dac;
                    }
                }
                if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);
                if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);

                if (!synthetic) {
                    if (a3_out.exposure_changed) {
                        (VOID)DadaSensorBusApplyExposureGain(sensor_stream, lens_id, a3_out.exp_lines, a3_out.gain_q8);
                        /* Wait for new sensor exposure to propagate through Sensor(2) + HW Pipeline(1..3) */
                        gStream.AeHoldoffFrames = use_pipe3 ? 5u : (use_pipeline ? 4u : 2u);
                    }
                    if (a3_out.vcm_changed) {
                        (VOID)DadaVcmSetPosition(lens_id, a3_out.vcm_dac, NULL);
                        /* On 30fps 2-stage pipeline, OFE(N+1) was already polled at old DAC; skip 1 frame
                         * here + 1 frame in StepAf(af_settle_skip) so Frame N+3 is 100% settled at new DAC. */
                        gStream.AfHoldoffFrames = (use_pipeline && !use_pipe3 && requested_fps < 45u) ? 1u : 0u;
                    }
                }
            } else {
                stats = gStream.Last3aStats;
                a3_out = gStream.Last3aOut;
            }

            reply->MeanLumaQ8 = stats.mean_luma_q8;
            reply->Sharpness = stats.center_sharpness;
            reply->ExpLines = a3_out.exp_lines;
            reply->GainQ8 = a3_out.gain_q8;
            reply->GainRQ8 = a3_out.gain_r_q8;
            reply->GainGQ8 = a3_out.gain_g_q8;
            reply->GainBQ8 = a3_out.gain_b_q8;
            reply->VcmDac = a3_out.vcm_dac;
            reply->AfState = a3_out.af_state;
            reply->AeConverged = a3_out.ae_converged;
            reply->AwbConverged = a3_out.awb_converged;
            reply->AfConverged = a3_out.af_converged;
        }
        t_after_3a = KeQueryInterruptTime();
    }

    /* Step 4: Deliver header (+ pixel payload when output buffer fits) */
    reply->Step = 4u;
    reply->FrameIndex = (ULONG)InterlockedIncrement((volatile LONG *)&gStream.FramesDelivered) - 1u;
    {
        ULONG hw_exec = (ofe_ran || ipe_ran)
                            ? (ULONG)InterlockedIncrement((volatile LONG *)&gStream.HwFramesExecuted)
                            : gStream.HwFramesExecuted;
        ULONG hw_flags = 0u;
        if (use_ofe) hw_flags |= DADA_ISP_FRAME_HW_USE_OFE;
        if (use_ipe) hw_flags |= DADA_ISP_FRAME_HW_USE_IPE;
        if (ofe_ran) hw_flags |= DADA_ISP_FRAME_HW_OFE_EXECUTED;
        if (ipe_ran) hw_flags |= DADA_ISP_FRAME_HW_IPE_EXECUTED;
        if (flash_synced) hw_flags |= DADA_ISP_FRAME_HW_FLASH_SYNCED;
        if (ois_mode != DADA_OIS_MODE_OFF && ois_mode != DADA_OIS_MODE_FALLBACK_BYPASS) hw_flags |= DADA_ISP_FRAME_HW_OIS_ACTIVE;
        if (is_fallback) hw_flags |= DADA_ISP_FRAME_HW_BLOB_FALLBACK;
        if (awb_applied) hw_flags |= DADA_ISP_FRAME_HW_AWB_APPLIED;
        reply->Reserved = hw_flags | ((hw_exec & 0xFFFFu) << DADA_ISP_FRAME_HW_COUNT_SHIFT);
    }
    reply->Width = out_w;
    reply->Height = out_h;
    reply->Stride = out_stride;
    reply->FrameBytes = out_fbytes;
    reply->TimestampUs = KeQueryInterruptTime() / 10ULL;

    if (want_payload) {
        if (!payload_copied) {
            PUCHAR dst = (PUCHAR)out_buf + sizeof(*reply);
            if (raw_only) {
                RtlCopyMemory(dst, final_va, raw_bytes);
            } else if (gray_l8) {
                if (final_w == out_w && final_h == out_h && final_stride == out_stride) {
                    RtlCopyMemory(dst, final_va, out_fbytes);
                } else {
                    L8ResizeCopy(final_va, final_w, final_h, final_stride, dst, out_w, out_h, out_stride);
                }
            } else if (final_w == out_w && final_h == out_h && final_stride == out_stride) {
                RtlCopyMemory(dst, final_va, out_fbytes);
            } else {
                Nv12ResizeCopy(final_va, final_w, final_h, final_stride, dst, out_w, out_h, out_stride);
            }
        }
        reply->FrameOffset = sizeof(*reply);
        *out_written = sizeof(*reply) + out_fbytes;
    } else {
        reply->FrameOffset = 0u;
        *out_written = sizeof(*reply);
    }
    {
        const ULONGLONG t_done = KeQueryInterruptTime();
        if (frame_idx >= 2u) {
            if (use_pipe3 || use_pipeline) {
                gStream.PerfPollTicks += (t_after_poll - t_step0);
                gStream.PerfOfeTicks  += (t_after_ofe  - t_step0);
                gStream.PerfIpeTicks  += (t_after_ipe  - t_after_ofe);
            } else {
                gStream.PerfPollTicks += (t_after_poll - t_step0);
                gStream.PerfOfeTicks  += (t_after_ofe  - t_after_poll);
                gStream.PerfIpeTicks  += (t_after_ipe  - t_after_ofe);
            }
            gStream.PerfPostTicks += (t_after_post - t_after_ipe);
            gStream.Perf3aTicks   += (t_after_3a   - t_after_post);
            gStream.PerfCopyTicks += (t_done       - t_after_3a);
            if (gStream.PerfLumaSeqCount < 16u) {
                gStream.PerfLumaSeq[gStream.PerfLumaSeqCount++] = (UCHAR)(reply->MeanLumaQ8 >> 8);
            }
            gStream.PerfFrames++;
        }
    }
    status = STATUS_SUCCESS;

done:
    if (!NT_SUCCESS(status) && gStream.LastHwDiag != 0u) {
        reply->Reserved = gStream.LastHwDiag;
        const ULONG err_core_idx = ((gStream.LastHwDiag >> 28u) == 1u) ? 1u : 0u;
        ISP_CORE_RUNTIME *ecore = &gCores[err_core_idx];
        if (ecore->SharedVa) {
            DADA_HFI_Q_HDR *dbg_q = DadaHfiGetQueueHeader(ecore->SharedVa, DADA_HFI_Q_DBG_INDEX);
            if (dbg_q && dbg_q->qhdr_write_idx > 0u) {
                ULONG dbg_bytes = dbg_q->qhdr_write_idx * 4u;
                if (dbg_bytes > DADA_HFI_DBG_Q_BYTES) dbg_bytes = DADA_HFI_DBG_Q_BYTES;
                UCHAR *dbg_snap = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_HFI_DBG_Q_BYTES, 'sDdI');
                if (dbg_snap) {
                    RtlCopyMemory(dbg_snap, ecore->SharedVa + DADA_HFI_DBG_RING_OFFSET, DADA_HFI_DBG_Q_BYTES);
                    UCHAR dummy_tail[512];
                    RtlZeroMemory(dummy_tail, sizeof(dummy_tail));
                    (VOID)SaveRawDebugRingToFile(dbg_snap, dbg_bytes,
                        (err_core_idx == 1u)
                            ? L"\\??\\C:\\ProgramData\\Dada\\Isp\\ofe_dbg.log"
                            : L"\\??\\C:\\ProgramData\\Dada\\Isp\\ipe_dbg.log",
                        dummy_tail);
                    ExFreePool(dbg_snap);
                }
            }
        }
    }
    reply->NtStatus = status;
    if (*out_written == 0u) *out_written = sizeof(*reply);
    InterlockedDecrement(&gStream.InFlightFrames);
    if (gStreamFrameLock != NULL) WdfWaitLockRelease(gStreamFrameLock);
    return status;
}

NTSTATUS DadaIspStreamClose(_In_ const DADA_ISP_STREAM_CLOSE_REQ *req,
                            _Out_ DADA_ISP_STREAM_CLOSE_REPLY *reply) {
    const DADA_ISP_STREAM_CLOSE_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->StreamHandle = in_req.StreamHandle;

    ULONG delivered = 0u, dropped = 0u;
    NTSTATUS status = QuiesceAndCloseStream(in_req.StreamHandle, TRUE, NULL, FALSE, &delivered, &dropped);
    reply->FramesDelivered = delivered;
    reply->DroppedFrames = dropped;
    reply->NtStatus = status;
    return status;
}

VOID DadaIspOnFileClose(_In_opt_ WDFFILEOBJECT file_obj) {
    if (file_obj == NULL) return;
    (VOID)QuiesceAndCloseStream(0u, FALSE, file_obj, TRUE, NULL, NULL);
}

VOID DadaIspPowerDown(VOID) {
    gShuttingDownDevice = TRUE;
    if (gWarmIcpTimer != NULL) {
        (VOID)WdfTimerStop(gWarmIcpTimer, TRUE);
    }
    (VOID)QuiesceAndCloseStream(0u, FALSE, NULL, TRUE, NULL, NULL);

    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    const BOOLEAN release_warm_bus = gWarmIcpBusHeld;
    gWarmIcpHeld = FALSE;
    gWarmIcpBusHeld = FALSE;
    ReleaseIspHrTimerLocked();
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);

    if (g3aLock != NULL) WdfWaitLockAcquire(g3aLock, NULL);
    for (ULONG i = 0u; i < DADA_LENS_COUNT; i++) {
        gLast3aLumaQ8[i] = 0u;
        gLast3aSharpness[i] = 0ULL;
    }
    if (g3aLock != NULL) WdfWaitLockRelease(g3aLock);

    (VOID)DadaFlashForceOff();
    for (ULONG i = 0u; i < DADA_LENS_COUNT; i++) {
        (VOID)DadaVcmParkAndStandby(i);
        (VOID)DadaOisShutdown(i);
    }
    DadaSensorBusPowerDown();
    DadaHwDevicesPowerDown();

    gIcpBus.SmmuReady = FALSE;
    if (gCores[0].Booted || gCores[1].Booted) {
        DADA_ISP_BOOT_REPLY dummy;
        (VOID)ShutdownIcpInternal(DADA_ISP_CORE_BOTH, &dummy);
    }
    if (release_warm_bus && !gCores[0].HwWedged && !gCores[1].HwWedged) {
        DadaIspIcpBusRelease();
    }
    for (ULONG i = 0; i < 2u; i++) {
        if (gCores[i].SharedVa && !gCores[i].Booted && !gCores[i].HwWedged && !gCores[i].UnsafeToTeardown) {
            MmFreeContiguousMemorySpecifyCache(gCores[i].SharedVa, DADA_HFI_SHARED_TOTAL_BYTES, MmNonCached);
            gCores[i].SharedVa = NULL;
            gCores[i].SharedPa.QuadPart = 0;
        }
    }
    gShuttingDownDevice = FALSE;
}

VOID DadaIspCleanupAll(VOID) {
    DadaIspPowerDown();
    DestroyPostWorkers();
    if (gStreamLock != NULL) WdfWaitLockAcquire(gStreamLock, NULL);
    StreamDmaCacheFreeAll();
    if (gStreamLock != NULL) WdfWaitLockRelease(gStreamLock);
    if (gIcpBus.SmmuSinkAllocVa != NULL &&
        !gCores[0].Booted && !gCores[1].Booted &&
        !gCores[0].HwWedged && !gCores[1].HwWedged &&
        !gCores[0].UnsafeToTeardown && !gCores[1].UnsafeToTeardown) {
        StreamCacheCleanInvalidate(gIcpBus.SmmuSinkAllocVa, gIcpBus.SmmuSinkAllocBytes);
        MmFreeContiguousMemorySpecifyCache(gIcpBus.SmmuSinkAllocVa, gIcpBus.SmmuSinkAllocBytes, MmCached);
        gIcpBus.SmmuSinkAllocVa = NULL;
        gIcpBus.SmmuSinkAllocBytes = 0u;
        gIcpBus.SmmuSinkLoVa = NULL;
        gIcpBus.SmmuSinkLoPa = 0ULL;
        gIcpBus.SmmuSinkHiVa = NULL;
        gIcpBus.SmmuSinkHiPa = 0ULL;
        gIcpBus.SmmuSinkholeActive = FALSE;
    }
    for (ULONG i = 0u; i < 2u; i++) {
        if (gCores[i].HfiWaitTimer != NULL) {
            ExDeleteTimer(gCores[i].HfiWaitTimer, TRUE, TRUE, NULL);
            gCores[i].HfiWaitTimer = NULL;
        }
    }
    DadaHwDevicesCleanup();
    DadaSensorBusCleanup();
}

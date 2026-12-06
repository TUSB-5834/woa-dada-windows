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
#include "../platform/lock.h"
#include "../dada-touch/drv/smmu_broker.h"
#include "../qcom-cam/csiphy-regs.h"
#include "../qcom-cam/cphy-lanes.h"
#include "../qcom-cam/mnoc-qos.h"
#include "../qcom-cam/scm-qos-payload.h"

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

#define QCOM_SCM_INTERRUPTED           1
#define QCOM_SCM_WAITQ_SLEEP           2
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
    ISP_RPMH_VOTE BcmVotes[8];
    ULONG BcmVoteCount;
    ISP_REG_SAVE BusSaves[64];
    ULONG BusSaveCount;
    ULONG CrmOriginal;
    ULONG CrmBwStates[2];
    ULONG CrmPerfMask;
    ULONG CrmPerfOriginal[4];
    ULONG CrmPerfStates[4][2];
} ISP_ICP_BUS;

static ISP_ICP_BUS gIcpBus = {0};
static WDFDEVICE gIspDevice = NULL;

VOID DadaIspSetDevice(_In_opt_ WDFDEVICE device) {
    gIspDevice = device;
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

static NTSTATUS RpmhVoteRail(PUCHAR db, PUCHAR rsc, const CHAR *name, ULONG mv_or_lvl, BOOLEAN is_arc,
                             ISP_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap)
{
    return RpmhVoteRailEx(db, rsc, name, mv_or_lvl, is_arc, TRUE, votes, vote_cnt, vote_cap);
}

static NTSTATUS RpmhWriteRaw(PUCHAR db, PUCHAR rsc, const CHAR *name, ULONG raw_val) {
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = CmdDbLookup(db, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    return RpmhXfer(rsc, addr, &raw_val, 1u, TRUE);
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
    if (forced) return PollReg(base, off, 0x80000000u, 0u, 10000u);
    SleepUs(10u);
    return STATUS_SUCCESS;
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
static NTSTATUS RpmhVoteBcm(PUCHAR db, PUCHAR rsc, const CHAR *name, BOOLEAN enable_only,
                            BOOLEAN restore_on_release,
                            ISP_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap);

static NTSTATUS TopPowerAcquire(VOID) {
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

    /* Vote MMNOC/GEMNOC/MC_VIRT BCMs + ACV (VALID=1!) BEFORE enabling TITAN_TOP_GDSC */
    static const struct { const CHAR *name; BOOLEAN en_only; } kTopBcms[] = {
        { "MM0", FALSE }, { "MM1", TRUE }, { "SH1", TRUE },
        { "CN0", TRUE  }, { "SH0", FALSE }, { "MC0", FALSE },
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kTopBcms) && NT_SUCCESS(st); i++) {
        st = RpmhVoteBcm(gTopPower.Db, gTopPower.Rsc, kTopBcms[i].name, kTopBcms[i].en_only, FALSE,
                         gTopPower.Votes, &gTopPower.VoteCount, RTL_NUMBER_OF(gTopPower.Votes));
    }
    if (NT_SUCCESS(st)) {
        st = RpmhWriteRaw(gTopPower.Db, gTopPower.Rsc, "ACV", 0x6000000Bu);
    }

    static const ULONG kGccGates[] = {
        0xA0004u, 0x26004u, 0x26034u, 0x26014u, 0x26024u, 0x2600Cu, 0x26010u, 0x26008u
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
        { 0x10100u, 0x10020Eu }, /* cam_cc_slow_ahb_clk_src  = 80 MHz */
        { 0x100DCu, 0x100203u }, /* cam_cc_fast_ahb_clk_src  = 300 MHz */
        { 0x1126Cu, 0x10021Fu }, /* cam_cc_cci_0_clk_src     = 37.5 MHz */
        { 0x11288u, 0x10021Fu }, /* cam_cc_cci_1_clk_src     = 37.5 MHz */
        { 0x11214u, 0x100203u }, /* cam_cc_icp_0_clk_src     = 300 MHz */
        { 0x1123Cu, 0x100203u }, /* cam_cc_icp_1_clk_src     = 300 MHz */
        { 0x11364u, 0x100001u }, /* cam_cc_sleep/xo ref */
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kCamRcgs) && NT_SUCCESS(st); i++) {
        st = EnableRcg(gTopPower.Saves, &gTopPower.SaveCount, RTL_NUMBER_OF(gTopPower.Saves),
                       gTopPower.Camcc, kCamRcgs[i].rcg, kCamRcgs[i].cfg, TRUE);
    }

    /* Enable CAMCC core AHB, CCI0/1, ICP0/1 core + AHB branches (omit CAMNOC AXI 0x11310 which needs CRM/BCM) */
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

static VOID TopPowerRelease(VOID) {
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
static NTSTATUS RpmhVoteBcm(PUCHAR db, PUCHAR rsc, const CHAR *name, BOOLEAN enable_only,
                            BOOLEAN restore_on_release,
                            ISP_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap)
{
    if (restore_on_release && *vote_cnt >= vote_cap) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = CmdDbLookup(db, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    if (((addr >> 16) & 7u) != 5u || len < 8u || (aux & 3u)) return STATUS_DEVICE_CONFIGURATION_ERROR;

    ULONG unit = Rd32(db, aux);
    ULONG width = Rd16(db, aux + 4u);
    if (!unit || (!width && !enable_only)) return STATUS_DATA_ERROR;

    ULONG orig = 0u;
    st = RpmhXfer(rsc, addr, &orig, 1u, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG x = (orig >> 14) & 0x3FFFu;
    ULONG y = orig & 0x3FFFu;
    ULONGLONG raw_vote = width ? ((2000000000ULL * width / 32ULL + unit - 1ULL) / unit) : 1ULL;
    ULONG vote = enable_only ? 1u : (ULONG)(raw_vote > 0x3FFFULL ? 0x3FFFULL : raw_vote);
    if (!enable_only && (orig & 0x20000000u) && y >= vote) return STATUS_SUCCESS;
    ULONG new_y = enable_only ? (y | 1u) : ((vote > y) ? vote : y);
    ULONG val = 0x60000000u | (x << 14) | new_y;
    if (restore_on_release) {
        ISP_RPMH_VOTE *v = &votes[*vote_cnt];
        v->Addr = addr;
        v->Count = 1u;
        v->Orig[0] = orig | 0x40000000u;
        (*vote_cnt)++;
    }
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

/* Standalone \Device\DadaSmmu generic map-streams ABI (0x00222604) + set-route ABI (0x00222608) + stage1 ABI (0x0022260C) */
#define ISP_SMMU_MAP_STREAMS_IOCTL    0x00222604u
#define ISP_SMMU_SET_ROUTE_IOCTL      0x00222608u
#define ISP_SMMU_STAGE1_IOCTL         0x0022260Cu
#define ISP_SMMU_MAX_REQ_STREAMS      4u

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t enable;
    uint32_t sid;
    uint32_t smr_mask;
    uint32_t actlr;
    uint32_t sctlr;
    uint32_t tcr;
    uint64_t ttbr0_pa;
} ISP_SMMU_STAGE1_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t route_reason;
    uint32_t slot;
    uint32_t bank;
    uint32_t cb_offset;
    uint32_t old_smr;
    uint32_t old_s2cr;
    uint32_t cb_fsr;
    uint32_t cb_far_lo;
    uint32_t cb_far_hi;
    uint32_t cb_fsynr0;
    uint32_t cb4_regs[4];
} ISP_SMMU_STAGE1_REPLY;

_Static_assert(sizeof(ISP_SMMU_STAGE1_REQ) == 40, "ISP_SMMU_STAGE1_REQ size mismatch");
_Static_assert(sizeof(ISP_SMMU_STAGE1_REPLY) == 64, "ISP_SMMU_STAGE1_REPLY size mismatch");

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t sid;
    uint32_t s2cr;
} ISP_SMMU_ROUTE_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t slot;
    uint32_t old_s2cr;
    uint32_t new_s2cr;
    uint32_t route_reason;
} ISP_SMMU_ROUTE_REPLY;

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
    DSS_SNAPSHOT snapshot;
    uint32_t count;
    uint32_t s2cr;
    uint32_t route_reason;
    uint32_t slots[ISP_SMMU_MAX_REQ_STREAMS];
    uint32_t smrs[ISP_SMMU_MAX_REQ_STREAMS];
} ISP_SMMU_MAP_REPLY;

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

static NTSTATUS SetSmmuCameraRoute(uint32_t sid, uint32_t target_s2cr, uint32_t *old_s2cr_out) {
    if (!gIspDevice) return STATUS_DEVICE_NOT_READY;
    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(gIspDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) return status;
    DECLARE_CONST_UNICODE_STRING(smmu_name, L"\\Device\\DadaSmmu");
    DECLARE_CONST_UNICODE_STRING(touch_name, L"\\Device\\DadaTouchDiag");
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&smmu_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    uint32_t ver = DADA_SMMU_BROKER_VERSION;
    if (!NT_SUCCESS(status)) {
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&touch_name, GENERIC_READ | GENERIC_WRITE);
        open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        status = WdfIoTargetOpen(target, &open_params);
        ver = 1u;
    }
    if (NT_SUCCESS(status)) {
        ISP_SMMU_ROUTE_REQ req = { sizeof(req), ver, sid, target_s2cr };
        ISP_SMMU_ROUTE_REPLY rep;
        RtlZeroMemory(&rep, sizeof(rep));
        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(1000));
        status = WdfIoTargetSendIoctlSynchronously(target, NULL, ISP_SMMU_SET_ROUTE_IOCTL,
                                                   &in_desc, &out_desc, &opts, NULL);
        if (NT_SUCCESS(status) && rep.route_reason != DSB_OK) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        if (NT_SUCCESS(status) && old_s2cr_out) {
            *old_s2cr_out = rep.old_s2cr;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return status;
}

#define ISP_STAGE1_PT_PAGES           12u
#define ISP_STAGE1_PT_BYTES           (ISP_STAGE1_PT_PAGES * 4096u)

static NTSTATUS ConfigureSmmuStage1(const ISP_SMMU_STAGE1_REQ *req, ISP_SMMU_STAGE1_REPLY *rep_out) {
    if (!gIspDevice || !req) return STATUS_DEVICE_NOT_READY;
    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(gIspDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) return status;
    DECLARE_CONST_UNICODE_STRING(smmu_name, L"\\Device\\DadaSmmu");
    DECLARE_CONST_UNICODE_STRING(touch_name, L"\\Device\\DadaTouchDiag");
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&smmu_name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    status = WdfIoTargetOpen(target, &open_params);
    uint32_t ver = req->version;
    if (!NT_SUCCESS(status)) {
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&touch_name, GENERIC_READ | GENERIC_WRITE);
        open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        status = WdfIoTargetOpen(target, &open_params);
        ver = 1u;
    }
    if (NT_SUCCESS(status)) {
        ISP_SMMU_STAGE1_REQ in_copy = *req;
        in_copy.version = ver;
        ISP_SMMU_STAGE1_REPLY rep;
        RtlZeroMemory(&rep, sizeof(rep));
        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &in_copy, sizeof(in_copy));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(1000));
        status = WdfIoTargetSendIoctlSynchronously(target, NULL, ISP_SMMU_STAGE1_IOCTL,
                                                   &in_desc, &out_desc, &opts, NULL);
        if (NT_SUCCESS(status) && rep.route_reason != DSB_OK) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        if (rep_out) *rep_out = rep;
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return status;
}

static NTSTATUS BuildStage1PageTables(
    PUCHAR pt_va,
    ULONGLONG pt_pa,
    ULONGLONG iova_base,
    ULONGLONG dma_pa,
    ULONG map_bytes,
    BOOLEAN non_cacheable
) {
    RtlZeroMemory(pt_va, ISP_STAGE1_PT_BYTES);
    ULONGLONG *l1 = (ULONGLONG *)(pt_va + 0x0000u);
    ULONG next_l2 = 0u;
    ULONG next_l3 = 0u;
    const ULONGLONG guard_pa = pt_pa + 11u * 4096ULL;
    const ULONGLONG pte_flags = non_cacheable ? 0xF43ULL : 0xF47ULL;

    const ULONGLONG base_off = dma_pa & 0xFFFULL;
    const ULONGLONG frame_iova_start = iova_base & ~0xFFFULL;
    const ULONGLONG frame_pa_start = dma_pa & ~0xFFFULL;
    const ULONG frame_pages = (ULONG)((base_off + (ULONGLONG)map_bytes + 0xFFFULL) >> 12);
    const ULONG pre_guard_pages = (frame_iova_start >= 32ULL * 4096ULL) ? 32u : 0u;
    const ULONG post_guard_pages = 32u;
    const ULONG total_pages = pre_guard_pages + frame_pages + post_guard_pages;
    const ULONGLONG map_iova_start = frame_iova_start - (ULONGLONG)pre_guard_pages * 4096ULL;

    for (ULONG p = 0u; p < total_pages; p++) {
        const ULONGLONG va = map_iova_start + (ULONGLONG)p * 4096ULL;
        const ULONGLONG target_pa =
            (p < pre_guard_pages || p >= pre_guard_pages + frame_pages)
            ? guard_pa
            : (frame_pa_start + (ULONGLONG)(p - pre_guard_pages) * 4096ULL);
        const ULONG i1 = (ULONG)((va >> 30) & 0x3FULL);
        const ULONG i2 = (ULONG)((va >> 21) & 0x1FFULL);
        const ULONG i3 = (ULONG)((va >> 12) & 0x1FFULL);

        if ((l1[i1] & 3ULL) == 0ULL) {
            if (next_l2 >= 2u) return STATUS_BUFFER_OVERFLOW;
            ULONGLONG l2_pa = pt_pa + (ULONGLONG)(1u + next_l2) * 4096ULL;
            l1[i1] = (l2_pa & 0x0000FFFFFFFFF000ULL) | 3ULL;
            next_l2++;
        }
        ULONG l2_slot = (ULONG)(((l1[i1] & 0x0000FFFFFFFFF000ULL) - (pt_pa + 4096ULL)) >> 12);
        ULONGLONG *l2 = (ULONGLONG *)(pt_va + (1u + l2_slot) * 4096u);

        if ((l2[i2] & 3ULL) == 0ULL) {
            if (next_l3 >= 8u) return STATUS_BUFFER_OVERFLOW;
            ULONGLONG l3_pa = pt_pa + (ULONGLONG)(3u + next_l3) * 4096ULL;
            l2[i2] = (l3_pa & 0x0000FFFFFFFFF000ULL) | 3ULL;
            next_l3++;
        }
        ULONG l3_slot = (ULONG)(((l2[i2] & 0x0000FFFFFFFFF000ULL) - (pt_pa + 3u * 4096ULL)) >> 12);
        ULONGLONG *l3 = (ULONGLONG *)(pt_va + (3u + l3_slot) * 4096u);
        l3[i3] = (target_pa & 0x0000FFFFFFFFF000ULL) | pte_flags;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return STATUS_SUCCESS;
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
        static const uint32_t ids0[4]   = { 0x1820u, 0x1800u, 0x1980u, 0x1C00u };
        static const uint32_t masks0[4] = { 0x0000u, 0x00C0u, 0x0000u, 0x0000u };
        static const uint32_t ids1[2]   = { 0x1860u, 0x18A0u };
        static const uint32_t masks1[2] = { 0x0000u, 0x0000u };
        status = SendSmmuMapBatch(target, 0x304D4143u /* "CAM0" */, 4u, ids0, masks0);
        if (NT_SUCCESS(status)) {
            status = SendSmmuMapBatch(target, 0x314D4143u /* "CAM1" */, 2u, ids1, masks1);
        }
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
            gIcpBus.SmmuReady = TRUE;
        } else if (NT_SUCCESS(status)) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return status;
}

static VOID IcpBusRelease(VOID);

static NTSTATUS IcpBusAcquireEx(BOOLEAN enable_tfe0_before_crm) {
    if (gIcpBus.RefCount > 0u) {
        gIcpBus.RefCount++;
        return STATUS_SUCCESS;
    }

    NTSTATUS st = TopPowerAcquire();
    if (!NT_SUCCESS(st)) return st;
    gIcpBus.TopAcquired = TRUE;
    gIcpBus.BcmVoteCount = 0u;
    gIcpBus.BusSaveCount = 0u;
    gIcpBus.CrmOwned = FALSE;
    gIcpBus.CpasBusOn = FALSE;
    gIcpBus.CrmPerfMask = 0u;

    /* 1. Request Apps SMMU camera/ICP identity bypass routes from single owner dada-smmu/dada-touch */
    st = EnsureSmmuCameraConfigured();
    if (!NT_SUCCESS(st)) goto fail;

    if (enable_tfe0_before_crm) {
        st = EnablePll(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x3000u, 0x25u, 0x8777u, 0x0400u);
        if (NT_SUCCESS(st)) {
            st = EnableGdsc(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                            gTopPower.Camcc, DADA_CAMCC_TFE0_GDSC);
        }
        if (!NT_SUCCESS(st)) goto fail;
    }

    /* 2. BCM interconnects already voted in TopPowerAcquire() prior to TITAN_TOP_GDSC */

    /* 3. Map CAM_CRM (0x0ADCB000) & CPAS (0x0AC04000) */
    gIcpBus.Crm  = MapMmio(DADA_CAM_CRM_PHYS, DADA_CAM_CRM_SIZE, FALSE);
    gIcpBus.Cpas = MapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, FALSE);
    if (!gIcpBus.Crm || !gIcpBus.Cpas) {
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
        TopSaveWr32(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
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
    static const ULONG kPerfDomains[4] = { 0u, 2u, 6u, 7u };
    for (ULONG i = 0; i < 4u && NT_SUCCESS(st); i++) {
        ULONG dom = kPerfDomains[i];
        ULONG off = 0x11Cu + dom * 0x20u;
        gIcpBus.CrmPerfOriginal[i]  = Rd32(crm, off) & 7u;
        gIcpBus.CrmPerfStates[i][0] = Rd32(crm, off + 4u) & 7u;
        gIcpBus.CrmPerfStates[i][1] = Rd32(crm, off + 8u) & 7u;
        gIcpBus.CrmPerfMask |= (1u << i);
        ULONG perf = gIcpBus.CrmPerfOriginal[i] ? gIcpBus.CrmPerfOriginal[i] : 1u;
        st = CrmTransfer(crm, off, perf);
        if (NT_SUCCESS(st)) {
            ULONG states[2] = { perf, perf };
            st = CrmWriteStates(crm, off, states);
        }
    }
    if (!NT_SUCCESS(st)) goto fail;

    /* 5. Enable CAMNOC RT + NRT AXI branches and release CPAS Q-channel */
    st = EnableBranch(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                      gTopPower.Camcc, 0x11300u, FALSE);
    if (NT_SUCCESS(st)) {
        st = EnableBranch(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                          gTopPower.Camcc, 0x11310u, FALSE);
    }
    if (!NT_SUCCESS(st)) goto fail;

    PUCHAR cpas = gIcpBus.Cpas;
    TopSaveWr32(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves), cpas, 0xECu, 0u);
    TopSaveWr32(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves), cpas, 0xF4u, 0u);
    gIcpBus.CpasBusOn = TRUE;
    (VOID)PollReg(cpas, 0xF0u, 1u, 0u, 20000u);
    (VOID)PollReg(cpas, 0xF8u, 1u, 0u, 20000u);
    SleepUs(10u);
    Wr32(cpas, 0xECu, 1u);
    Wr32(cpas, 0xF4u, 1u);
    (VOID)PollReg(cpas, 0xF0u, 1u, 1u, 20000u);
    (VOID)PollReg(cpas, 0xF8u, 1u, 1u, 20000u);

    /* 6. Enable IPE0 (ICP0 engine) & OFE (ICP1 engine) PLL1/PLL2 + GDSCs + RCGs + branches
     *    Verified against upstream Linux camcc-sm8750.c & Xiaomi 15 live.dtb */
    st = EnablePll(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                   gTopPower.Camcc, 0x1000u, 0x22u, 0xA2AAu, 0x0400u); /* PLL1: 332.5 MHz out_even */
    if (NT_SUCCESS(st)) {
        st = EnablePll(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x2000u, 0x23u, 0x4AAAu, 0x0400u); /* PLL2: 338.8 MHz out_even */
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
        /* cam_cc_ipe_nps_clk_src (0x10190) -> src 4 (PLL1_OUT_EVEN), div 1 */
        st = EnableRcg(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x10190u, 0x100401u, TRUE);
    }
    if (NT_SUCCESS(st)) {
        /* cam_cc_ofe_clk_src (0x1011C) -> src 5 (PLL2_OUT_EVEN), div 1 */
        st = EnableRcg(gIcpBus.BusSaves, &gIcpBus.BusSaveCount, RTL_NUMBER_OF(gIcpBus.BusSaves),
                       gTopPower.Camcc, 0x1011Cu, 0x100501u, TRUE);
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
                          gTopPower.Camcc, kIpeOfeBranches[i], FALSE);
    }
    if (!NT_SUCCESS(st)) goto fail;

    gIcpBus.RefCount = 1u;
    return STATUS_SUCCESS;

fail:
    gIcpBus.RefCount = 1u;
    IcpBusRelease();
    return st;
}

static NTSTATUS IcpBusAcquire(VOID) {
    return IcpBusAcquireEx(FALSE);
}

static VOID IcpBusRelease(VOID) {
    if (gIcpBus.RefCount == 0u) return;
    gIcpBus.RefCount--;
    if (gIcpBus.RefCount > 0u) return;

    if (gIcpBus.CpasBusOn && gIcpBus.Cpas) {
        Wr32(gIcpBus.Cpas, 0xECu, 0u);
        Wr32(gIcpBus.Cpas, 0xF4u, 0u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 0u, 50000u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 0u, 50000u);
        gIcpBus.CpasBusOn = FALSE;
    }
    if (gIcpBus.CrmOwned && gIcpBus.Crm) {
        static const ULONG kPerfDomains[4] = { 0u, 2u, 6u, 7u };
        for (ULONG i = 4u; i > 0u; i--) {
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
    TopRestoreAllRegs(gIcpBus.BusSaves, gIcpBus.BusSaveCount);
    gIcpBus.BusSaveCount = 0u;
    if (gIcpBus.Cpas) { MmUnmapIoSpace(gIcpBus.Cpas, DADA_CPAS_SIZE); gIcpBus.Cpas = NULL; }
    if (gIcpBus.Crm)  { MmUnmapIoSpace(gIcpBus.Crm, DADA_CAM_CRM_SIZE); gIcpBus.Crm = NULL; }
    if (gTopPower.Rsc && gIcpBus.BcmVoteCount > 0u) {
        RpmhRestoreAll(gTopPower.Rsc, gIcpBus.BcmVotes, gIcpBus.BcmVoteCount);
        gIcpBus.BcmVoteCount = 0u;
    }
    if (gIcpBus.TopAcquired) {
        TopPowerRelease();
        gIcpBus.TopAcquired = FALSE;
    }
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

/* ---- Snapshot (pure read-only, clock-gated safe) ---- */
VOID DadaIspFillSnapshot(_Out_ DADA_ISP_SNAPSHOT *out) {
    RtlZeroMemory(out, sizeof(*out));
    out->Size = sizeof(*out);
    out->Abi = DADA_ISP_ABI_VERSION;

    /* Never touch CAMCC (0x0ADE0000) unless GCC_CAMERA_AHB_CBCR (0x00126004) CLK_OFF (bit 31) is clear.
     * Reading unclocked CAMCC on SM8750 stalls the AHB/NOC bus and hangs the SoC. */
    BOOLEAN camcc_clocked = FALSE;
    PUCHAR gcc = MapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, TRUE);
    if (gcc) {
        ULONG gcc_cam_ahb = Rd32(gcc, 0x26004u);
        camcc_clocked = ((gcc_cam_ahb & 0x80000000u) == 0u);
        MmUnmapIoSpace(gcc, DADA_GCC_SIZE);
    }

    if (camcc_clocked) {
        PUCHAR camcc = MapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, TRUE);
        if (camcc) {
            out->TitanTopGdsc = Rd32(camcc, DADA_CAMCC_TITAN_TOP_GDSC + 4u);
            out->Ipe0Gdsc     = Rd32(camcc, DADA_CAMCC_IPE0_GDSC + 4u);
            out->OfeGdsc      = Rd32(camcc, DADA_CAMCC_OFE_GDSC + 4u);
            MmUnmapIoSpace(camcc, DADA_CAMCC_SIZE);
        }
    }

    /* Only read camera core registers when our driver actively holds TopPower & AHB branch clocks */
    if (camcc_clocked && gTopPower.RefCount > 0u && (out->TitanTopGdsc & 0x10000u)) {
        PUCHAR cpas = MapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, TRUE);
        if (cpas) {
            out->CpasHwVersion   = Rd32(cpas, 0u);
            out->CpasFeatureInfo = Rd32(cpas, 4u);
            MmUnmapIoSpace(cpas, DADA_CPAS_SIZE);
        }
        PUCHAR crm = MapMmio(DADA_CAM_CRM_PHYS, DADA_CAM_CRM_SIZE, TRUE);
        if (crm) {
            out->CrmVersion = Rd32(crm, 0x4D00u);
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

    /* Read-only Apps SMMU audit (never writes 0x15000000, synchronized with shared platform lock) */
    PLATFORM_LOCK_GUARD guard = {0};
    if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
        PUCHAR smmu = MapMmio(DADA_APPS_SMMU_PHYS, DADA_APPS_SMMU_SIZE, TRUE);
        if (smmu) {
            out->SmmuId0 = Rd32(smmu, 0x20u);
            out->SmmuId1 = Rd32(smmu, 0x24u);
            ULONG slots = out->SmmuId0 & 0xFFu;
            if (slots > 128u) slots = 128u;
            for (ULONG i = 0; i < slots; i++) {
                ULONG smr = Rd32(smmu, 0x800u + i * 4u);
                if (!(smr & 0x80000000u)) continue;
                ULONG sid = smr & 0x7FFFu, mask = (smr >> 16) & 0x7FFFu;
                if (((sid ^ 0x1C00u) & ~mask) == 0u) out->SmmuIfeRouteFound = 1u;
                if (((sid ^ 0x1820u) & ~mask) == 0u || ((sid ^ 0x1800u) & ~mask) == 0u) out->SmmuIcpRouteFound = 1u;
            }
            MmUnmapIoSpace(smmu, DADA_APPS_SMMU_SIZE);
        }
        (VOID)PlatformLockRelease(&guard);
    }

    for (ULONG i = 0; i < 2u; i++) {
        if (gCores[i].Booted && gCores[i].SharedVa) CaptureCoreDebugLog(&gCores[i]);
        out->Core[i] = gCores[i].State;
        out->Core[i].PasId = gCores[i].PasId;
        out->Core[i].CarveoutPhys = gCores[i].CarveoutPhys;
        out->Core[i].CarveoutSize = gCores[i].CarveoutSize;
        out->Core[i].CarveoutReservedOk = IsCarveoutReserved(gCores[i].CarveoutPhys, gCores[i].CarveoutSize) ? 1u : 0u;
    }
}

/* ---- Single ICP Core PAS Boot + CSR Handshake ---- */
static NTSTATUS BootOneIcpCore(ISP_CORE_RUNTIME *core, BOOLEAN set_remstate) {
    DADA_ISP_CORE_STATE *st = &core->State;
    RtlZeroMemory(st, sizeof(*st));
    st->PasId = core->PasId;
    st->CarveoutPhys = core->CarveoutPhys;
    st->CarveoutSize = core->CarveoutSize;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;

    st->Step = 1u;
    st->CarveoutReservedOk = IsCarveoutReserved(core->CarveoutPhys, core->CarveoutSize) ? 1u : 0u;
    if (!st->CarveoutReservedOk) {
        st->NtStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        return st->NtStatus;
    }

    /* Read .mdt header & validate ELF32 Xtensa segments against 8 MiB carveout */
    st->Step = 2u;
    WCHAR path[260];
    FormatSegPath(path, RTL_NUMBER_OF(path), core->FwPrefix, 0u, TRUE);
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
        FormatSegPath(path, RTL_NUMBER_OF(path), core->FwPrefix, i, FALSE);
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

    /* Step 7: Allocate 64 KiB NonCached HFI shared region (<4 GiB) & program ICP v2.1 CSR */
    st->Step = 7u;
    if (!core->SharedVa) {
        core->SharedVa = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(
            DADA_HFI_SHARED_TOTAL_BYTES, low, high, bound, MmNonCached);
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
    status = IcpBusAcquire();
    if (!NT_SUCCESS(status)) {
        st->NtStatus = status;
        return status;
    }
    status = ScmCall(QCOM_SCM_FN_PAS_AUTH_AND_RESET, 1u, core->PasId, 0, 0, st);
    if (!NT_SUCCESS(status)) {
        IcpBusRelease();
        st->NtStatus = status;
        return status;
    }
    core->RemoteStateSet = FALSE;
    if (set_remstate) {
        if (NT_SUCCESS(ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 1u, core->PasId, 0, NULL))) {
            core->RemoteStateSet = TRUE;
        }
    }

    /* Step 9: ICP v2.1 CSR handshake (verified against SM8750 cam_icp_v2_dev.c & hfi.c) */
    st->Step = 9u;
    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        (VOID)ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, st);
        IcpBusRelease();
        st->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return st->NtStatus;
    }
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
        /* Immediately shut down failed ICP core so its internal WDT0 can never fire later */
        if (core->RemoteStateSet) {
            (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
            core->RemoteStateSet = FALSE;
        }
        (VOID)ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, st);
        IcpBusRelease();
        core->Booted = FALSE;
        st->Booted = 0u;
        st->Step = 10u;
        st->NtStatus = status;
        return status;
    }

    core->Booted = TRUE;
    st->Booted = 1u;
    st->Step = 10u;
    st->NtStatus = status;
    return status;
}

NTSTATUS DadaIspBootIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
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
    if (!core->Booted || !core->SharedVa) {
        reply->NtStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    /* On SM8750 ICP v2.1, HOST2ICPINT (+0x300) and OB_IRQ (+0x200..+0x210) live inside icp_csr */
    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* 1. Enqueue HFI_CMD_SYS_INIT + HFI_CMD_SYS_PING and ring CSR +0x300 doorbell */
    reply->Step = 1u;
    DADA_HFI_PKT_SYS_INIT init_cmd;
    DadaHfiBuildSysInit(&init_cmd);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &init_cmd, sizeof(init_cmd)) != 0) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
        reply->NtStatus = STATUS_IO_DEVICE_ERROR;
        return STATUS_IO_DEVICE_ERROR;
    }
    Wr32(csr, ICP_CSR_HOST2ICPINT, 1u);

    DADA_HFI_PKT_SYS_PING ping_cmd;
    DadaHfiBuildSysPing(&ping_cmd, in_req.ClientData);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &ping_cmd, sizeof(ping_cmd)) != 0) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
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
    if (!core->Booted || !core->SharedVa) {
        reply->NtStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    PUCHAR csr = MapMmio(core->CsrPhys, DADA_ICP0_CSR_SIZE, FALSE);
    if (!csr) {
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    const ULONG cmd_type = (in_req.CoreIndex == 0u) ? DADA_HFI_CMD_IPEBPS_CREATE_HANDLE : DADA_HFI_CMD_OFE_CREATE_HANDLE;
    const ULONG ack_type = (in_req.CoreIndex == 0u) ? DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK : DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK;
    const ULONG htype = in_req.HandleType ? in_req.HandleType : DADA_HFI_HANDLE_TYPE_RT;

    reply->Step = 1u;
    DADA_HFI_PKT_CREATE_HANDLE cmd;
    DadaHfiBuildCreateHandle(&cmd, cmd_type, htype, in_req.UserArg1, in_req.UserArg2);
    if (DadaHfiQueueWrite(core->SharedVa, DADA_HFI_Q_CMD_INDEX, &cmd, sizeof(cmd)) != 0) {
        MmUnmapIoSpace(csr, DADA_ICP0_CSR_SIZE);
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
    reply->Step = 3u;
    reply->NtStatus = status;
    return status;
}

NTSTATUS DadaIspShutdownIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    NTSTATUS overall = STATUS_SUCCESS;
    for (ULONG i = 0; i < 2u; i++) {
        if (core_mask != DADA_ISP_CORE_BOTH && core_mask != i) continue;
        ISP_CORE_RUNTIME *core = &gCores[i];
        if (core->Booted) {
            if (core->RemoteStateSet) {
                (VOID)ScmCall(QCOM_SCM_FN_SET_REMOTE_STATE, 2u, 0u, core->PasId, 0, NULL);
                core->RemoteStateSet = FALSE;
            }
            NTSTATUS st = ScmCall(QCOM_SCM_FN_PAS_SHUTDOWN, 1u, core->PasId, 0, 0, &core->State);
            if (!NT_SUCCESS(st) && NT_SUCCESS(overall)) overall = st;
            core->Booted = FALSE;
            core->State.Booted = 0u;
            IcpBusRelease();
        }
    }
    reply->Core[0] = gCores[0].State;
    reply->Core[1] = gCores[1].State;
    reply->OverallStatus = overall;
    return overall;
}

/* ---- Xiaomi 15 OVX9100 (Wide) / S5KJN5 (Tele3x) Safe CCI Probe ---- */
static VOID SaveWr32(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG off, ULONG val) {
    TopSaveWr32(saves, cnt, cap, base, off, val);
}

static VOID TlmmClaimPin(ISP_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR tlmm, ULONG pin, ULONG low10) {
    ULONG off = pin * 0x1000u;
    ULONG orig = Rd32(tlmm, off);
    ULONG ctl = (orig & ~0x3FFu) | (low10 & 0x3FFu);
    /* SM8750 TLMM: when BIT(11) EGPIO_PRESENT is set (e.g. gpio6 CAM_RESET1),
     * BIT(12) EGPIO_ENABLE MUST be set to 1 so Apps TLMM owns the pad instead of LPI/SSC! */
    if (orig & (1u << 11)) ctl |= (1u << 12);
    SaveWr32(saves, cnt, cap, tlmm, off, ctl);
}

static VOID RestoreAllRegs(ISP_REG_SAVE *saves, ULONG cnt) {
    TopRestoreAllRegs(saves, cnt);
}

NTSTATUS DadaIspProbeSensor(_In_ const DADA_ISP_SENSOR_REQ *req, _Out_ DADA_ISP_SENSOR_REPLY *reply) {
    /* Copy req before zeroing reply because METHOD_BUFFERED aliases input & output buffers */
    const DADA_ISP_SENSOR_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;
    reply->SensorIndex = in_req.SensorIndex;

    const BOOLEAN is_tele = (in_req.SensorIndex == DADA_ISP_SENSOR_TELE_S5KJN5);
    if (in_req.SensorIndex > DADA_ISP_SENSOR_TELE_S5KJN5) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    /* Decoded from Xiaomi 15 com.qti.sensormodule.*.bin + live.dtb */
    const UCHAR  slave7     = is_tele ? 0x2Du : 0x10u; /* S5KJN5 0x5a>>1, OVX9100 0x20>>1 */
    const USHORT id_reg     = is_tele ? 0x0000u : 0x300Au;
    const USHORT expect_id  = is_tele ? 0x38E5u : 0x5650u;
    const ULONG  avdd_gpio  = is_tele ? 129u : 127u;
    const ULONG  reset_gpio = is_tele ? 113u : 6u;
    const ULONG  mclk_gpio  = is_tele ? 92u : 90u;
    const ULONG  sda_gpio   = is_tele ? 117u : 115u;
    const ULONG  scl_gpio   = is_tele ? 118u : 116u;
    const ULONGLONG cci_pa  = is_tele ? DADA_CCI1_PHYS : DADA_CCI0_PHYS;

    reply->SlaveAddress7Bit = slave7;
    reply->IdRegister = id_reg;
    reply->ExpectedChipId = expect_id;

    PUCHAR db     = MapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    PUCHAR rsc    = MapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    PUCHAR tlmm   = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR camcc  = MapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, FALSE);
    PUCHAR mclkcc = MapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);
    PUCHAR cci    = MapMmio(cci_pa, DADA_CCI0_SIZE, FALSE);

    if (!db || !rsc || !tlmm || !camcc || !mclkcc || !cci) {
        if (cci)    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
        if (mclkcc) MmUnmapIoSpace(mclkcc, DADA_CAM_MCLKCC_SIZE);
        if (camcc)  MmUnmapIoSpace(camcc, DADA_CAMCC_SIZE);
        if (tlmm)   MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
        if (rsc)    MmUnmapIoSpace(rsc, DADA_RSC_DRV2_SIZE);
        if (db)     MmUnmapIoSpace(db, DADA_CMD_DB_SIZE);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ISP_RPMH_VOTE votes[12];
    ULONG vote_cnt = 0;
    ISP_REG_SAVE saves[24];
    ULONG save_cnt = 0;
    BOOLEAN top_acquired = FALSE;
    NTSTATUS status = STATUS_SUCCESS;

    /* Step 1: Acquire SM8750 camera top power + exact OVX9100 / S5KJN5 power-up sequence */
    reply->Step = 1u;
    status = TopPowerAcquire();
    if (NT_SUCCESS(status)) top_acquired = TRUE;
    if (NT_SUCCESS(status)) {
        /* Hold Reset LOW first so OmniVision/Samsung see a clean rising edge after rails + MCLK stabilize */
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, reset_gpio, 0x201u);
        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, reset_gpio * 0x1000u + 4u, 0u);
    }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(db, rsc, "bobb2", 3296u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(2u); }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(db, rsc, is_tele ? "ldom7" : "ldob2", is_tele ? 3104u : 3304u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(1u); }
    if (NT_SUCCESS(status)) {
        /* VANA AVDD LDO enable GPIO (gpio127 for Wide, gpio129 for Tele3x) */
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, avdd_gpio, 0x203u);
        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, avdd_gpio * 0x1000u + 4u, 2u);
        SleepMs(1u);
    }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(db, rsc, "ldob10", 1800u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(1u); }
    if (!is_tele && NT_SUCCESS(status)) {
        /* pm_v8i_s7 (smpi7, DTB 1224..1340 mV, init 1256 mV) is the parent buck supplying pm_v8i_l1 (ldoi1 1.2V VDIG) */
        status = RpmhVoteRail(db, rsc, "smpi7", 1300u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes));
        SleepMs(1u);
    }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(db, rsc, is_tele ? "ldob11" : "ldoi1", is_tele ? 1000u : 1200u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(2u); }

    /* Step 2: Configure MCLK1/MCLK3 (19.2 MHz XO) + CCI pinmux AFTER power rails stabilize */
    if (NT_SUCCESS(status)) {
        reply->Step = 2u;
        const ULONG mclk_rcg  = is_tele ? 0x4054u : 0x401Cu;
        const ULONG mclk_cbcr = is_tele ? 0x406Cu : 0x4034u;
        status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), mclkcc, mclk_rcg, 1u, FALSE);
        if (NT_SUCCESS(status)) status = EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), mclkcc, mclk_cbcr, FALSE);
    }

    if (NT_SUCCESS(status)) {
        reply->Step = 3u;
        /* MCLK + CCI SDA/SCL mux (matching dada_cci_i2c_sda1_active/scl1_active: func=1, bias-disable=0, drv=2mA) */
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, mclk_gpio, 0x204u);
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, sda_gpio, 4u);
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, scl_gpio, 4u);
        SleepMs(2u);
        /* Release Reset HIGH */
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, reset_gpio, 0x203u);
        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, reset_gpio * 0x1000u + 4u, 2u);
        SleepMs(10u);
    }

    if (NT_SUCCESS(status)) {
        reply->Step = 4u;
        reply->CciVersion = Rd32(cci, 0u);
        if (reply->CciVersion < 0x10000000u || reply->CciVersion == MAXULONG) {
            status = STATUS_REVISION_MISMATCH;
        } else {
            /* Reset CCI & configure Fast timing (matches qcom-cam/cci.c) */
            Wr32(cci, 0xC08u, 0x01000000u);
            Wr32(cci, 0xC00u, 1u);
            Wr32(cci, 4u, 0x3F001u);
            status = PollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
            if (NT_SUCCESS(status)) {
                Wr32(cci, 0xC08u, 0x61FFF000u);
                Wr32(cci, 0xC00u, 1u);
                /* CCI1 master0 (mbase=0x100, Q0=0x300, M0_RD_DONE=0x1) for Tele3x,
                 * CCI0 master1 (mbase=0x200, Q0=0x500, M1_RD_DONE=0x1000) for Wide */
                ULONG mbase = is_tele ? 0x100u : 0x200u;
                ULONG qbase = is_tele ? 0x300u : 0x500u;
                ULONG qtrig = is_tele ? 1u : 4u;
                ULONG done_bit = is_tele ? 0x00000001u : 0x00001000u;
                Wr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
                Wr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
                Wr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
                Wr32(cci, mbase + 0x0Cu, 0x3Eu);
                Wr32(cci, mbase + 0x10u, 0x63u);

                /* Drain any stale RX FIFO words before read */
                ULONG lvl = Rd32(cci, mbase + 0x1Cu);
                if (lvl <= 16u) {
                    while (lvl--) (VOID)Rd32(cci, mbase + 0x18u);
                }

                uint32_t words[5] = {0};
                ULONG wcnt = DadaCciEncodeRead16(slave7, id_reg, 2u, words);
                for (ULONG i = 0; i < wcnt; i++) Wr32(cci, qbase + 0x10u, words[i]);
                Wr32(cci, qbase + 0x00u, wcnt);
                Wr32(cci, 8u, qtrig);

                status = PollReg(cci, 0xC0Cu, done_bit, done_bit, 50000u);
                reply->CciIrq = Rd32(cci, 0xC0Cu);
                if (NT_SUCCESS(status)) {
                    ULONG raw = Rd32(cci, mbase + 0x18u);
                    ULONG id = (((raw >> 8) & 0xFFu) << 8) | ((raw >> 16) & 0xFFu);
                    reply->ObservedChipId = id;
                    reply->ChipIdMatched = (id == expect_id) ? 1u : 0u;
                }
                /* If Wide OVX9100 NACKed at 0x10, recover CCI and also probe OmniVision alternate strap 0x36 */
                if (!NT_SUCCESS(status) && !is_tele && (reply->CciIrq & 0x20000000u)) {
                    Wr32(cci, 0x34u, 2u);
                    (VOID)PollReg(cci, 0xC0Cu, 0x04000000u, 0x04000000u, 20000u);
                    Wr32(cci, 0xC08u, 0x04000000u);
                    Wr32(cci, 0xC00u, 1u);
                    Wr32(cci, 4u, 0x3F001u);
                    (VOID)PollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
                    Wr32(cci, 0xC08u, 0x61FFF000u);
                    Wr32(cci, 0xC00u, 1u);
                    Wr32(cci, 0x34u, 0u);
                    Wr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
                    Wr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
                    Wr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
                    Wr32(cci, mbase + 0x0Cu, 0x3Eu);
                    Wr32(cci, mbase + 0x10u, 0x63u);

                    uint32_t alt_words[5] = {0};
                    ULONG alt_cnt = DadaCciEncodeRead16(0x36u, id_reg, 2u, alt_words);
                    for (ULONG i = 0; i < alt_cnt; i++) Wr32(cci, qbase + 0x10u, alt_words[i]);
                    Wr32(cci, qbase + 0x00u, alt_cnt);
                    Wr32(cci, 8u, qtrig);
                    NTSTATUS alt_st = PollReg(cci, 0xC0Cu, done_bit, done_bit, 50000u);
                    if (NT_SUCCESS(alt_st)) {
                        status = alt_st;
                        reply->SlaveAddress7Bit = 0x36u;
                        reply->CciIrq = Rd32(cci, 0xC0Cu);
                        ULONG raw = Rd32(cci, mbase + 0x18u);
                        ULONG id = (((raw >> 8) & 0xFFu) << 8) | ((raw >> 16) & 0xFFu);
                        reply->ObservedChipId = id;
                        reply->ChipIdMatched = (id == expect_id) ? 1u : 0u;
                    } else {
                        /* Diagnostic fallback: check Wide EEPROM (0x50) + read back TLMM pin levels
                         * into ObservedChipId (with ChipIdMatched=0):
                         *   bit 0: avdd_gpio (127) IN, bit 1: avdd OUT
                         *   bit 2: reset_gpio (6) IN,  bit 3: reset OUT
                         *   bit 4: sda (115) IN,       bit 5: scl (116) IN
                         *   bit 8: EEPROM 0x50 ACKed on CCI0 M1 */
                        ULONG diag_bits =
                            ((Rd32(tlmm, avdd_gpio * 0x1000u + 4u) & 3u) << 0) |
                            ((Rd32(tlmm, reset_gpio * 0x1000u + 4u) & 3u) << 2) |
                            ((Rd32(tlmm, sda_gpio * 0x1000u + 4u) & 1u) << 4) |
                            ((Rd32(tlmm, scl_gpio * 0x1000u + 4u) & 1u) << 5);
                        Wr32(cci, 0x34u, 2u);
                        (VOID)PollReg(cci, 0xC0Cu, 0x04000000u, 0x04000000u, 20000u);
                        Wr32(cci, 0xC08u, 0x04000000u);
                        Wr32(cci, 0xC00u, 1u);
                        Wr32(cci, 4u, 0x3F001u);
                        (VOID)PollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
                        Wr32(cci, 0xC08u, 0x61FFF000u);
                        Wr32(cci, 0xC00u, 1u);
                        Wr32(cci, 0x34u, 0u);
                        Wr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
                        Wr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
                        Wr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
                        Wr32(cci, mbase + 0x0Cu, 0x3Eu);
                        Wr32(cci, mbase + 0x10u, 0x63u);
                        uint32_t ee_words[5] = {0};
                        ULONG ee_cnt = DadaCciEncodeRead16(0x50u, 0x0000u, 2u, ee_words);
                        for (ULONG i = 0; i < ee_cnt; i++) Wr32(cci, qbase + 0x10u, ee_words[i]);
                        Wr32(cci, qbase + 0x00u, ee_cnt);
                        Wr32(cci, 8u, qtrig);
                        if (NT_SUCCESS(PollReg(cci, 0xC0Cu, done_bit, done_bit, 50000u))) {
                            diag_bits |= 0x0100u;
                        }
                        reply->ObservedChipId = 0xD000u | diag_bits;
                    }
                }
            } else {
                reply->CciIrq = Rd32(cci, 0xC0Cu);
            }
        }
    }

    /* Strictly restore all modified TLMM/MCLKCC/CAMCC registers and RPMh votes */
    RestoreAllRegs(saves, save_cnt);
    RpmhRestoreAll(rsc, votes, vote_cnt);
    if (top_acquired) TopPowerRelease();

    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
    MmUnmapIoSpace(mclkcc, DADA_CAM_MCLKCC_SIZE);
    MmUnmapIoSpace(camcc, DADA_CAMCC_SIZE);
    MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
    MmUnmapIoSpace(rsc, DADA_RSC_DRV2_SIZE);
    MmUnmapIoSpace(db, DADA_CMD_DB_SIZE);

    reply->NtStatus = status;
    return status;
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
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;
    LARGE_INTEGER off = {0};
    st = ZwWriteFile(h, NULL, NULL, NULL, &iosb, (PVOID)buf, size, &off, NULL);
    ZwClose(h);
    return (NT_SUCCESS(st) && iosb.Information == size) ? STATUS_SUCCESS : (NT_SUCCESS(st) ? STATUS_IO_DEVICE_ERROR : st);
}

static NTSTATUS Cci0M1WriteByte(PUCHAR cci, UCHAR slave7, USHORT addr, UCHAR val) {
    Wr32(cci, 0xC08u, 0x60FFF000u);
    Wr32(cci, 0xC00u, 1u);
    uint32_t words[5] = {0};
    ULONG cnt = DadaCciEncodeWrite16x8(slave7, addr, val, words);
    for (ULONG i = 0; i < cnt; i++) Wr32(cci, 0x510u, words[i]);
    Wr32(cci, 0x500u, cnt);
    Wr32(cci, 8u, 4u); /* trigger M1 Q0 */
    const ULONGLONG deadline = KeQueryInterruptTime() + 200000ULL; /* 20 ms */
    for (;;) {
        ULONG irq = Rd32(cci, 0xC0Cu);
        if (irq & 0x60EE6000u) return STATUS_IO_DEVICE_ERROR;
        if (irq & 0x00010000u) {
            Wr32(cci, 0xC08u, irq & 0x60FFF000u);
            Wr32(cci, 0xC00u, 1u);
            return STATUS_SUCCESS;
        }
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(20u);
    }
}

static VOID WritePhyTable(PUCHAR phy, const PHY_REG *tbl, ULONG cnt, ULONG settle) {
    for (ULONG i = 0; i < cnt; i++) {
        ULONG val = tbl[i].Value;
        if (tbl[i].Kind == 1u && settle) val = settle & 0xFFu;
        if (tbl[i].Kind == 2u && settle) val = (settle >> 8) & 0xFFu;
        if (tbl[i].Kind == 3u) continue;
        Wr32(phy, tbl[i].Address, val);
        if (tbl[i].Delay) SleepUs(tbl[i].Delay);
    }
}

static NTSTATUS ResetCsid0(PUCHAR csid) {
    Wr32(csid, 0x88u, 0u);
    Wr32(csid, 0x8Cu, 1u);
    Wr32(csid, 0x14u, 1u);
    Wr32(csid, 0x0Cu, 0x11u);
    Wr32(csid, 0x10u, 1u);
    NTSTATUS st = PollReg(csid, 0x84u, 1u, 1u, 50000u);
    if (NT_SUCCESS(st)) {
        Wr32(csid, 0x8Cu, 1u);
        Wr32(csid, 0x14u, 1u);
    }
    return st;
}

NTSTATUS DadaIspCaptureRaw(_In_ const DADA_ISP_CAPTURE_REQ *req, _Out_ DADA_ISP_CAPTURE_REPLY *reply) {
    const DADA_ISP_CAPTURE_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi = DADA_ISP_ABI_VERSION;

    if (InterlockedCompareExchange(&gIspBusy, 1, 0) != 0) {
        reply->NtStatus = STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    const BOOLEAN rx_only = ((in_req.Flags & 1u) != 0u);
    const BOOLEAN frame_mode = ((in_req.Flags & 2u) != 0u);
    const BOOLEAN prime_tfe = ((in_req.Flags & 4u) != 0u);
    const BOOLEAN do_scm_qos = ((in_req.Flags & 8u) != 0u);
    const BOOLEAN force_dt_2b = ((in_req.Flags & 0x10u) != 0u);
    const BOOLEAN crm_order = ((in_req.Flags & 0x20u) != 0u);
    const BOOLEAN use_cached = ((in_req.Flags & 0x40u) != 0u);
    const BOOLEAN no_pix_store = ((in_req.Flags & 0x80u) != 0u);
    const BOOLEAN do_rdi_qos = ((in_req.Flags & 0x4000u) != 0u);
    const BOOLEAN do_prefetch = ((in_req.Flags & 0x8000u) != 0u);
    const BOOLEAN shift_256 = ((in_req.Flags & 0x200000u) != 0u);
    const BOOLEAN ubwc_zero = ((in_req.Flags & 0x400000u) != 0u);
    const BOOLEAN force_hf = ((in_req.Flags & 0x800000u) != 0u);
    const BOOLEAN do_nocread = ((in_req.Flags & 0x1000000u) != 0u);
    const BOOLEAN do_tbu64 = ((in_req.Flags & 0x2000000u) != 0u);
    const BOOLEAN use_lowpa = ((in_req.Flags & 0x4000000u) != 0u);
    const BOOLEAN even_only = ((in_req.Flags & 0x8000000u) != 0u);
    const BOOLEAN do_tbu_atos = ((in_req.Flags & 0x10000000u) != 0u);
    const BOOLEAN force_rt_on = ((in_req.Flags & 0x20000000u) != 0u);
    const BOOLEAN do_shdrm = ((in_req.Flags & 0x40000000u) != 0u);
    const BOOLEAN do_vcrop16 = ((in_req.Flags & 0x80000000u) != 0u);
    const BOOLEAN do_mnoc_pre = ((in_req.ExtraFlags & 1u) != 0u);
    const BOOLEAN do_cap_fe = ((in_req.ExtraFlags & 2u) != 0u);
    const BOOLEAN do_pay_fmt = ((in_req.ExtraFlags & 4u) != 0u);
    const BOOLEAN do_rdi_only = ((in_req.ExtraFlags & 8u) != 0u);
    const BOOLEAN do_hcrop_inv = ((in_req.ExtraFlags & 0x10u) != 0u);
    const BOOLEAN do_epd = ((in_req.ExtraFlags & 0x20u) != 0u);
    const BOOLEAN do_vc_mode = ((in_req.ExtraFlags & 0x40u) != 0u);
    const BOOLEAN do_eotp = ((in_req.ExtraFlags & 0x80u) != 0u);
    const BOOLEAN do_init_4680 = ((in_req.ExtraFlags & 0x100u) != 0u);
    const BOOLEAN do_stride_256 = ((in_req.ExtraFlags & 0x200u) != 0u);
    const BOOLEAN do_vcrop = ((in_req.ExtraFlags & 0x400u) != 0u);
    const BOOLEAN do_ctxt1 = ((in_req.ExtraFlags & 0x800u) != 0u);
    const BOOLEAN shift_512 = ((in_req.ExtraFlags & 0x1000u) != 0u);
    const BOOLEAN use_highpa = ((in_req.ExtraFlags & 0x2000u) != 0u);
    const BOOLEAN do_tightpoll = ((in_req.ExtraFlags & 0x4000u) != 0u);
    const BOOLEAN do_ubwc1026 = ((in_req.ExtraFlags & 0x8000u) != 0u);
    const BOOLEAN do_skip_mnoc = ((in_req.ExtraFlags & 0x10000u) != 0u);
    const BOOLEAN do_acv = ((in_req.ExtraFlags & 0x20000u) != 0u);
    const BOOLEAN do_crm_hi = ((in_req.ExtraFlags & 0x40000u) != 0u);
    const BOOLEAN use_tfe1 = ((in_req.ExtraFlags & 0x80000u) != 0u);
    const BOOLEAN do_altcb = ((in_req.ExtraFlags & 0x100000u) != 0u);
    const BOOLEAN do_throt_read = ((in_req.ExtraFlags & 0x200000u) != 0u);
    const BOOLEAN do_throt_sync = ((in_req.ExtraFlags & 0x400000u) != 0u);
    const BOOLEAN do_mnoc_byp = ((in_req.ExtraFlags & 0x800000u) != 0u);
    const BOOLEAN do_s1pt     = ((in_req.ExtraFlags & 0x01000000u) != 0u);
    const BOOLEAN do_s1nc     = ((in_req.ExtraFlags & 0x02000000u) != 0u);
    const BOOLEAN do_s1mask3  = ((in_req.ExtraFlags & 0x04000000u) != 0u);
    const BOOLEAN use_tfe2    = ((in_req.ExtraFlags & 0x08000000u) != 0u);
    const BOOLEAN do_qtbinit  = ((in_req.QtbFlags & 1u) != 0u);
    const BOOLEAN do_qtb18mdp = ((in_req.QtbFlags & 2u) != 0u);
    const BOOLEAN do_qtb1p    = ((in_req.QtbFlags & 4u) != 0u);
    const BOOLEAN do_qtbrestore = ((in_req.QtbFlags & 8u) != 0u);
    const BOOLEAN do_no_qmip  = ((in_req.QtbFlags & 0x10u) != 0u);
    const BOOLEAN do_gem_read = ((in_req.QtbFlags & 0x20u) != 0u);
    const BOOLEAN do_gem_sync = ((in_req.QtbFlags & 0x40u) != 0u);
    const BOOLEAN do_crm_hw   = ((in_req.QtbFlags & 0x80u) != 0u);
    const BOOLEAN do_noscid   = ((in_req.QtbFlags & 0x100u) != 0u);
    const BOOLEAN do_mnoc_err = ((in_req.QtbFlags & 0x200u) != 0u);
    const BOOLEAN do_mm1bw    = ((in_req.QtbFlags & 0x400u) != 0u);
    const BOOLEAN do_qtbvote  = ((in_req.ExtraFlags & 0x10000000u) != 0u);
    const BOOLEAN do_waitsafe = ((in_req.ExtraFlags & 0x20000000u) != 0u);
    const BOOLEAN do_s1id     = ((in_req.ExtraFlags & 0x40000000u) != 0u);
    const BOOLEAN do_sbmclr   = ((in_req.ExtraFlags & 0x80000000u) != 0u);
    BOOLEAN smmu_route_changed = FALSE;
    BOOLEAN smmu_s1_active = FALSE;
    uint32_t smmu_route_orig = 0u;
    PUCHAR s1_pt_va = NULL;
    PMDL s1_pt_mdl = NULL;
    ULONGLONG s1_pt_pa = 0ULL;
    ULONGLONG tfe_dma_addr = 0ULL;
    const ULONG pa_shift = (shift_256 ? 0x100u : 0u) + (shift_512 ? 0x200u : 0u);
    const ULONG target_dt = ((in_req.Flags >> 8) & 0x3Fu) ? ((in_req.Flags >> 8) & 0x3Fu) : 0x2Bu;
    const ULONG target_vc = (in_req.Flags >> 16) & 0x1Fu;
    ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 5000u) ? in_req.TimeoutMs : 1000u;
    reply->FirstNonZeroOff = MAXULONG;
    reply->NocRtErrFirstSample = MAXULONG;

    /* Step 1: Load locally staged OVX9100 mode register table (C:\ProgramData\Dada\Isp\ovx9100_mode24.bin) */
    reply->Step = 1u;
    PUCHAR reg_blob = NULL;
    ULONG reg_blob_sz = 0u;
    NTSTATUS status = ReadKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\ovx9100_mode24.bin",
                                     &reg_blob, &reg_blob_sz, 256u * 1024u);
    if (!NT_SUCCESS(status)) {
        reply->NtStatus = status;
        InterlockedExchange(&gIspBusy, 0);
        return status;
    }
    if (reg_blob_sz < sizeof(DADA_SENSOR_REG_BIN_HDR)) {
        ExFreePoolWithTag(reg_blob, 'fIsD');
        reply->NtStatus = STATUS_INVALID_IMAGE_FORMAT;
        InterlockedExchange(&gIspBusy, 0);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    const DADA_SENSOR_REG_BIN_HDR *hdr = (const DADA_SENSOR_REG_BIN_HDR *)reg_blob;
    const ULONG total_entries = (ULONG)hdr->init_count + hdr->mode_count + hdr->on_count + hdr->off_count;
    if (hdr->magic != DADA_SENSOR_REG_BIN_MAGIC || hdr->width == 0u || hdr->height == 0u ||
        hdr->stride == 0u || (hdr->stride & 15u) != 0u ||
        sizeof(*hdr) + total_entries * sizeof(DADA_SENSOR_REG_ENTRY) > reg_blob_sz) {
        ExFreePoolWithTag(reg_blob, 'fIsD');
        reply->NtStatus = STATUS_INVALID_IMAGE_FORMAT;
        InterlockedExchange(&gIspBusy, 0);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    const DADA_SENSOR_REG_ENTRY *entries = (const DADA_SENSOR_REG_ENTRY *)(reg_blob + sizeof(*hdr));
    const ULONG width = hdr->width;
    const ULONG height = hdr->height;
    const ULONG stride = hdr->stride;
    const ULONG frame_bytes = (stride * height + 0xFFu) & ~0xFFu;
    reply->Width = width;
    reply->Height = height;
    reply->Stride = stride;
    reply->FrameBytes = frame_bytes;

    /* Step 2: Allocate <4 GiB contiguous RAW10 frame buffer (when DMA enabled) */
    reply->Step = 2u;
    PUCHAR frame_va = NULL;
    PMDL frame_mdl = NULL;
    PHYSICAL_ADDRESS frame_pa = {0};
    PUCHAR dma_va = NULL;
    ULONGLONG dma_pa = 0ULL;
    const ULONG alloc_bytes = pa_shift ? (frame_bytes + 0x1000u) : frame_bytes;
    const MEMORY_CACHING_TYPE cache_type = use_cached ? MmCached : MmNonCached;
    if (!rx_only) {
        PHYSICAL_ADDRESS low = {0}, high = {0}, boundary = {0};
        if (use_highpa && use_lowpa) {
            low.QuadPart  = 0x886000000ULL;
            high.QuadPart = 0x9FF000000ULL;
        } else if (use_highpa) {
            low.QuadPart  = 0x100000000ULL;
            high.QuadPart = 0x0FFFFFFF0000ULL;
        } else {
            high.QuadPart = use_lowpa ? 0xBFFF0000ULL : 0xFFFF0000ULL;
        }
        frame_va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(alloc_bytes, low, high, boundary, cache_type);
        if (!frame_va) {
            ExFreePoolWithTag(reg_blob, 'fIsD');
            reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
            InterlockedExchange(&gIspBusy, 0);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        frame_pa = MmGetPhysicalAddress(frame_va);
        if ((!use_highpa && (frame_pa.HighPart != 0 || (ULONGLONG)frame_pa.QuadPart + alloc_bytes > 0x100000000ULL)) ||
            (use_highpa && ((ULONGLONG)frame_pa.QuadPart + alloc_bytes > 0x1000000000ULL)) ||
            (frame_pa.LowPart & 0xFFu) != 0u) {
            MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
            ExFreePoolWithTag(reg_blob, 'fIsD');
            reply->NtStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
            InterlockedExchange(&gIspBusy, 0);
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        if (use_cached) {
            frame_mdl = IoAllocateMdl(frame_va, alloc_bytes, FALSE, FALSE, NULL);
            if (!frame_mdl) {
                MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
                ExFreePoolWithTag(reg_blob, 'fIsD');
                reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
                InterlockedExchange(&gIspBusy, 0);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            MmBuildMdlForNonPagedPool(frame_mdl);
        }
        RtlZeroMemory(frame_va, alloc_bytes);
        if (frame_mdl) {
            KeFlushIoBuffers(frame_mdl, FALSE, TRUE);
            KeMemoryBarrier();
        }
        dma_va = frame_va + pa_shift;
        dma_pa = (ULONGLONG)frame_pa.QuadPart + (ULONGLONG)pa_shift;
        tfe_dma_addr = dma_pa;
        reply->FramePhys = dma_pa;

        if (do_s1pt) {
            PHYSICAL_ADDRESS pt_low = {0}, pt_high = {0}, pt_bound = {0};
            pt_high.QuadPart = 0xFFFF0000ULL;
            s1_pt_va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(ISP_STAGE1_PT_BYTES, pt_low, pt_high, pt_bound, MmCached);
            if (!s1_pt_va) {
                if (frame_mdl) IoFreeMdl(frame_mdl);
                MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
                ExFreePoolWithTag(reg_blob, 'fIsD');
                reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
                InterlockedExchange(&gIspBusy, 0);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            s1_pt_mdl = IoAllocateMdl(s1_pt_va, ISP_STAGE1_PT_BYTES, FALSE, FALSE, NULL);
            if (!s1_pt_mdl) {
                MmFreeContiguousMemorySpecifyCache(s1_pt_va, ISP_STAGE1_PT_BYTES, MmCached);
                if (frame_mdl) IoFreeMdl(frame_mdl);
                MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
                ExFreePoolWithTag(reg_blob, 'fIsD');
                reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
                InterlockedExchange(&gIspBusy, 0);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            MmBuildMdlForNonPagedPool(s1_pt_mdl);
            s1_pt_pa = (ULONGLONG)MmGetPhysicalAddress(s1_pt_va).QuadPart;
            tfe_dma_addr = do_s1id ? dma_pa : (0x0FF0000000ULL | (dma_pa & 0xFFFULL));
            NTSTATUS pt_st = BuildStage1PageTables(s1_pt_va, s1_pt_pa, tfe_dma_addr, dma_pa, frame_bytes, do_s1nc);
            if (!NT_SUCCESS(pt_st) || (s1_pt_pa & 0xFFFULL) != 0ULL) {
                IoFreeMdl(s1_pt_mdl);
                MmFreeContiguousMemorySpecifyCache(s1_pt_va, ISP_STAGE1_PT_BYTES, MmCached);
                if (frame_mdl) IoFreeMdl(frame_mdl);
                MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
                ExFreePoolWithTag(reg_blob, 'fIsD');
                reply->NtStatus = NT_SUCCESS(pt_st) ? STATUS_DEVICE_CONFIGURATION_ERROR : pt_st;
                InterlockedExchange(&gIspBusy, 0);
                return reply->NtStatus;
            }
            KeFlushIoBuffers(s1_pt_mdl, FALSE, TRUE);
            __asm__ volatile("dsb sy" ::: "memory");
            reply->SmmuS1Ttbr0Pa = s1_pt_pa;
            reply->SmmuS1Iova = tfe_dma_addr;
        }
    }

    /* Step 3: Map front-end MMIO (TLMM, MCLKCC, CCI0, CSIPHY3, CSID0, TFE0, MNOC) and acquire camera bus */
    reply->Step = 3u;
    PUCHAR tlmm   = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR mclkcc = MapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);
    PUCHAR cci    = MapMmio(DADA_CCI0_PHYS, DADA_CCI0_SIZE, FALSE);
    PUCHAR phy    = MapMmio(DADA_CSIPHY3_PHYS, DADA_CSIPHY3_SIZE, FALSE);
    PUCHAR csid   = MapMmio(use_tfe2 ? 0x0AD2D000ULL : (use_tfe1 ? 0x0AD2A000ULL : DADA_CSID0_PHYS), DADA_CSID0_SIZE, FALSE);
    PUCHAR tfe    = MapMmio(use_tfe2 ? 0x0ACA6000ULL : (use_tfe1 ? 0x0AC96000ULL : DADA_TFE0_PHYS), DADA_TFE0_SIZE, FALSE);
    PUCHAR mnoc   = MapMmio(DADA_MNOC_PHYS, DADA_MNOC_SIZE, FALSE);
    PUCHAR camnoc_ro = do_nocread ? MapMmio(0x0AD90000ULL, 0x9000u, TRUE) : NULL;
    PUCHAR camnrt_ro = do_nocread ? MapMmio(0x0AC62000ULL, 0x1000u, TRUE) : NULL;
    PUCHAR hftbu_ro  = (do_tbu64 || do_tbu_atos || do_qtbinit) ? MapMmio(0x017D2000ULL, 0x1000u, !(do_tbu_atos || do_qtbinit)) : NULL;
    PUCHAR mdptbu_ro = (do_tbu64 || do_qtbinit) ? MapMmio(0x017D0000ULL, 0x1000u, TRUE) : NULL;
    PUCHAR sftbu_ro  = (do_tbu64 || do_qtbinit) ? MapMmio(0x017D1000ULL, 0x1000u, TRUE) : NULL;

    ISP_RPMH_VOTE votes[32];
    ULONG vote_cnt = 0;
    ISP_REG_SAVE saves[128];
    ULONG save_cnt = 0;
    BOOLEAN bus_acquired = FALSE;
    BOOLEAN phy_on = FALSE;
    BOOLEAN rx_on = FALSE;
    BOOLEAN dma_on = FALSE;
    BOOLEAN stream_on = FALSE;

    if (!tlmm || !mclkcc || !cci || !phy || !csid || !tfe || !mnoc) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }

    static const ULONG kGcc7dOffs[10] = {
        0x7D014u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_sf_clk */
        0x7D054u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_sf_gds */
        0x7D018u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf01_clk */
        0x7D050u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf01_gds */
        0x7D070u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf23_clk */
        0x7D078u, /* gcc_hlos1_vote_mmnoc_mmu_qtb_hf23_gds */
        0x7D028u, /* gcc_hlos1_vote_all_smmu_mmu_clk */
        0x7D064u, /* gcc_hlos1_vote_all_smmu_mmu_gds */
        0x7D02Cu, /* gcc_hlos1_vote_mmu_tcu_clk */
        0x7D068u  /* gcc_hlos1_vote_mmu_tcu_gds */
    };
    {
        PUCHAR gcc_qtb = MapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, FALSE);
        if (gcc_qtb) {
            for (ULONG i = 0; i < 10u; i++) reply->Gcc7dBefore[i] = Rd32(gcc_qtb, kGcc7dOffs[i]);
            if (do_qtbvote) {
                PLATFORM_LOCK_GUARD gcc_guard = {0};
                if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
                    static const ULONG kVoteGds[5] = { 0x7D064u, 0x7D068u, 0x7D054u, 0x7D050u, 0x7D078u };
                    static const ULONG kVoteClk[5] = { 0x7D028u, 0x7D02Cu, 0x7D014u, 0x7D018u, 0x7D070u };
                    for (ULONG i = 0; i < 5u; i++) {
                        Wr32(gcc_qtb, kVoteGds[i], Rd32(gcc_qtb, kVoteGds[i]) | 1u);
                        (VOID)PollReg(gcc_qtb, kVoteGds[i], 0x80000000u, 0x80000000u, 20000u);
                    }
                    for (ULONG i = 0; i < 5u; i++) {
                        Wr32(gcc_qtb, kVoteClk[i], Rd32(gcc_qtb, kVoteClk[i]) | 1u);
                        const ULONGLONG c_end = KeQueryInterruptTime() + 200000ULL;
                        for (;;) {
                            ULONG top = Rd32(gcc_qtb, kVoteClk[i]) >> 28;
                            if (top == 0u || top == 2u || KeQueryInterruptTime() >= c_end) break;
                            SleepUs(20u);
                        }
                    }
                    (VOID)PlatformLockRelease(&gcc_guard);
                }
            }
            for (ULONG i = 0; i < 10u; i++) reply->Gcc7dAfter[i] = Rd32(gcc_qtb, kGcc7dOffs[i]);
            MmUnmapIoSpace(gcc_qtb, DADA_GCC_SIZE);
        }
    }

    PUCHAR throt_rt = NULL;
    PUCHAR gem_hf0 = NULL;
    PUCHAR gem_hf1 = NULL;
    status = IcpBusAcquireEx(crm_order);
    if (NT_SUCCESS(status) && do_no_qmip && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26004u, Rd32(gTopPower.Gcc, 0x26004u) | 3u);
            static const ULONG kQmipOffs[3] = { 0x26008u, 0x2600Cu, 0x26010u };
            for (ULONG i = 0; i < 3u; i++) {
                ULONG v = (Rd32(gTopPower.Gcc, kQmipOffs[i]) & ~1u) | 2u;
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, kQmipOffs[i], v);
            }
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (NT_SUCCESS(status) && (do_gem_read || do_gem_sync)) {
        gem_hf0 = MapMmio(0x24133000ULL, 0x1000u, !do_gem_sync);
        gem_hf1 = MapMmio(0x241B3000ULL, 0x1000u, !do_gem_sync);
        if (gem_hf0 && gem_hf1) {
            for (ULONG i = 0; i < 5u; i++) {
                reply->GemHf0Regs[i] = Rd32(gem_hf0, i * 4u);
                reply->GemHf1Regs[i] = Rd32(gem_hf1, i * 4u);
            }
            static const ULONG kQosExtOffs[5] = { 0x18u, 0x20u, 0x24u, 0x40u, 0x48u };
            for (ULONG i = 0; i < 5u; i++) {
                reply->GemHf0Ext[i] = Rd32(gem_hf0, kQosExtOffs[i]);
                reply->GemHf1Ext[i] = Rd32(gem_hf1, kQosExtOffs[i]);
            }
            if (do_gem_sync) {
                ULONG v0 = (reply->GemHf0Regs[2] & ~0x7Fu) | 0x08u;
                ULONG v1 = (reply->GemHf1Regs[2] & ~0x7Fu) | 0x08u;
                if (reply->GemHf0Regs[2] != v0) SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gem_hf0, 0x08u, v0);
                if (reply->GemHf1Regs[2] != v1) SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gem_hf1, 0x08u, v1);
                reply->GemHf0Regs[2] = Rd32(gem_hf0, 0x08u);
                reply->GemHf1Regs[2] = Rd32(gem_hf1, 0x08u);
            }
        }
    }
    if (NT_SUCCESS(status) && (do_throt_read || do_throt_sync)) {
        throt_rt = MapMmio(0x01000000ULL, 0x1000u, !do_throt_sync);
        if (throt_rt) {
            for (ULONG i = 0; i < 8u; i++) {
                reply->ThrottleRt0[i] = Rd32(throt_rt, i * 4u);
                reply->ThrottleRt1[i] = Rd32(throt_rt, 0x200u + i * 4u);
            }
            if (do_throt_sync) {
                for (ULONG i = 1u; i < 7u; i++) {
                    if (reply->ThrottleRt1[i] != reply->ThrottleRt0[i]) {
                        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), throt_rt, 0x200u + i * 4u, reply->ThrottleRt0[i]);
                    }
                }
            }
        }
    }
    if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
    bus_acquired = TRUE;

    if (mdptbu_ro) {
        reply->QtbCfgBefore[0] = Rd32(mdptbu_ro, 0x018u);
        reply->QtbCfgBefore[1] = Rd32(mdptbu_ro, 0x020u);
    }
    if (sftbu_ro) {
        reply->QtbCfgBefore[2] = Rd32(sftbu_ro, 0x018u);
        reply->QtbCfgBefore[3] = Rd32(sftbu_ro, 0x020u);
    }
    if (hftbu_ro) {
        reply->QtbCfgBefore[4] = Rd32(hftbu_ro, 0x018u);
        reply->QtbCfgBefore[5] = Rd32(hftbu_ro, 0x020u);
        if (do_qtbinit) {
            const ULONG orig18 = reply->QtbCfgBefore[4];
            const ULONG orig20 = reply->QtbCfgBefore[5];
            const ULONG val18  = do_qtb1p ? 0x8F000000u : (do_qtb18mdp ? 0x81180000u : 0x81000000u);
            const ULONG val20  = do_qtb1p ? 0x0000007Bu : 0x0000007Cu;
            const ULONG new18  = (orig18 & ~0xBF1FFFFFu) | val18;
            const ULONG new20  = (orig20 & ~0x7Fu) | val20;
            if (do_qtbrestore) {
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), hftbu_ro, 0x018u, new18);
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), hftbu_ro, 0x020u, new20);
            } else {
                Wr32(hftbu_ro, 0x018u, new18);
                Wr32(hftbu_ro, 0x020u, new20);
            }
            __asm__ volatile("dsb sy" ::: "memory");
        }
        reply->QtbCfgAfter[0] = Rd32(hftbu_ro, 0x018u);
        reply->QtbCfgAfter[1] = Rd32(hftbu_ro, 0x020u);
    }

    /* Step 4: Vote CSIPHY3 (ldof1 0.88V + ldog3 1.2V) + OVX9100 power rails + TFE0/CSIPHY3/CSID0 clocks */
    reply->Step = 4u;
    TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 6u, 0x201u); /* RESET1 LOW */
    SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 6u * 0x1000u + 4u, 0u);

    /* Keep shared L1F_AO (ldof1) & L3G_AO (ldog3) high-speed PHY rails enabled on RSC_DRV2 */
    status = RpmhVoteRailEx(gTopPower.Db, gTopPower.Rsc, "ldof1", 880u, FALSE, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes));
    if (NT_SUCCESS(status)) status = RpmhVoteRailEx(gTopPower.Db, gTopPower.Rsc, "ldog3", 1200u, FALSE, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes));
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(gTopPower.Db, gTopPower.Rsc, "bobb2", 3296u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(2u); }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(gTopPower.Db, gTopPower.Rsc, "ldob2", 3304u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(1u); }
    if (NT_SUCCESS(status)) {
        TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 127u, 0x203u); /* VANA HIGH */
        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 127u * 0x1000u + 4u, 2u);
        SleepMs(1u);
    }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(gTopPower.Db, gTopPower.Rsc, "ldob10", 1800u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(1u); }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(gTopPower.Db, gTopPower.Rsc, "smpi7", 1300u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(1u); }
    if (NT_SUCCESS(status)) { status = RpmhVoteRail(gTopPower.Db, gTopPower.Rsc, "ldoi1", 1200u, FALSE, votes, &vote_cnt, RTL_NUMBER_OF(votes)); SleepMs(2u); }
    if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (NT_SUCCESS(status) && do_acv && gTopPower.Db && gTopPower.Rsc) {
        static const struct { const CHAR *name; ULONG raw; } kAcvVotes[] = {
            { "MC1", 0x60000400u },
            { "MC2", 0x60000400u },
            { "MC3", 0x60000400u },
            { "MC4", 0x60003700u },
            { "MC0", 0x61965967u },
            { "SH1", 0x60000001u },
            { "SH2", 0x60000400u },
            { "SH3", 0x60000400u },
            { "SH4", 0x60000400u },
            { "SH5", 0x60001BC2u },
            { "SH0", 0x61965967u },
            { "MM1", 0x60000001u },
            { "MM0", 0x633E19F1u },
            { "CO0", 0x60000400u },
            { "UBW0", 0x60000400u },
            { "ACV", 0x6000000Fu },
        };
        for (ULONG i = 0; i < RTL_NUMBER_OF(kAcvVotes); i++) {
            (VOID)RpmhWriteRaw(gTopPower.Db, gTopPower.Rsc, kAcvVotes[i].name, kAcvVotes[i].raw);
        }
    }
    if (NT_SUCCESS(status) && do_mm1bw && gTopPower.Db && gTopPower.Rsc) {
        (VOID)RpmhWriteRaw(gTopPower.Db, gTopPower.Rsc, "SH1", 0x60680682u);
        (VOID)RpmhWriteRaw(gTopPower.Db, gTopPower.Rsc, "MM1", 0x60D4C6A6u);
    }
    if (NT_SUCCESS(status) && do_crm_hi && gIcpBus.Crm) {
        const ULONG bw_hi[2] = { 0xE0001967u, 0xE0001967u };
        (VOID)CrmTransfer(gIcpBus.Crm, 0x21Cu, 0xE0001967u);
        (VOID)CrmWriteStates(gIcpBus.Crm, 0x21Cu, bw_hi);
        Wr32(gIcpBus.Crm, 0x228u, 0xE0001967u);
        static const ULONG kHiDoms[3] = { 0u, 6u, 7u };
        for (ULONG i = 0; i < 3u; i++) {
            ULONG off = 0x11Cu + kHiDoms[i] * 0x20u;
            const ULONG p2[2] = { 2u, 2u };
            (VOID)CrmTransfer(gIcpBus.Crm, off, 2u);
            (VOID)CrmWriteStates(gIcpBus.Crm, off, p2);
        }
    }
    if (NT_SUCCESS(status) && do_crm_hw && gIcpBus.Crm) {
        static const ULONG kHwDoms[4] = { 0u, 2u, 6u, 7u };
        for (ULONG drv = 0u; drv < 3u; drv++) {
            const ULONG dbase = drv * 0x29Cu;
            SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gIcpBus.Crm, dbase + 0x00A0u, 0x60D6C000u);
            SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gIcpBus.Crm, dbase + 0x00A4u, 0x60D6C000u);
            for (ULONG k = 0u; k < 4u; k++) {
                const ULONG roff = dbase + kHwDoms[k] * 0x14u;
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gIcpBus.Crm, roff + 0x00u, 2u);
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), gIcpBus.Crm, roff + 0x04u, 2u);
            }
            if ((Rd32(gIcpBus.Crm, dbase + 0x00E0u) & 1u) == 0u) {
                Wr32(gIcpBus.Crm, dbase + 0x00DCu, 1u);
                (VOID)PollReg(gIcpBus.Crm, dbase + 0x00E0u, 1u, 0u, 5000u);
            }
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;

    /* Enable PLL3/PLL4/PLL5 (360.28 MHz for TFE0/TFE1/TFE2) + TFE GDSC + CSIPHY3/CSID/TFE RCGs & branches */
    if (!crm_order) {
        const ULONG tfe_pll  = use_tfe2 ? 0x5000u : (use_tfe1 ? 0x4000u : 0x3000u);
        const ULONG tfe_gdsc = use_tfe2 ? 0x110ECu : (use_tfe1 ? 0x11084u : DADA_CAMCC_TFE0_GDSC);
        const ULONG tfe_rcg  = use_tfe2 ? 0x11100u : (use_tfe1 ? 0x11098u : 0x11018u);
        status = EnablePll(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, tfe_pll, 0x25u, 0x8777u, 0x0400u);
        if (NT_SUCCESS(status)) status = EnableGdsc(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, tfe_gdsc);
        if (NT_SUCCESS(status)) status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, 0x11068u, 0x100105u, TRUE); /* cphy_rx 400MHz */
        if (NT_SUCCESS(status)) status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, 0x112C0u, 0x100105u, TRUE); /* csid 400MHz */
        if (NT_SUCCESS(status)) status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, tfe_rcg, 0x100601u, TRUE); /* tfe 360.28MHz */
    }
    if (NT_SUCCESS(status) && (use_tfe1 || use_tfe2) && gIcpBus.Crm) {
        const ULONG dom_off = use_tfe2 ? 0x15Cu : 0x13Cu;
        const ULONG p1[2] = { 1u, 1u };
        (VOID)CrmTransfer(gIcpBus.Crm, dom_off, 1u);
        (VOID)CrmWriteStates(gIcpBus.Crm, dom_off, p1);
    }
    if (NT_SUCCESS(status)) status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, 0x10064u, 0x100105u, TRUE); /* csi3phytimer 400MHz */
    static const ULONG kFrontBranches0[] = {
        0x1007Cu, /* cam_cc_csi3phytimer_clk */
        0x10080u, /* cam_cc_csiphy3_clk */
        0x10020u, /* cam_cc_csid_csiphy_rx_clk */
        0x112D8u, /* cam_cc_csid_clk */
        0x11030u, /* cam_cc_tfe_0_main_clk */
        0x11040u, /* cam_cc_camnoc_rt_tfe_0_main_clk */
        0x11044u, /* cam_cc_tfe_0_bayer_clk */
        0x11054u, /* cam_cc_camnoc_rt_tfe_0_bayer_clk */
        0x11060u, /* cam_cc_tfe_0_main_fast_ahb_clk */
        0x11064u, /* cam_cc_tfe_0_bayer_fast_ahb_clk */
    };
    static const ULONG kFrontBranches1[] = {
        0x1007Cu, /* cam_cc_csi3phytimer_clk */
        0x10080u, /* cam_cc_csiphy3_clk */
        0x10020u, /* cam_cc_csid_csiphy_rx_clk */
        0x112D8u, /* cam_cc_csid_clk */
        0x110B0u, /* cam_cc_tfe_1_main_clk */
        0x110C0u, /* cam_cc_camnoc_rt_tfe_1_main_clk */
        0x110C4u, /* cam_cc_tfe_1_bayer_clk */
        0x110D4u, /* cam_cc_camnoc_rt_tfe_1_bayer_clk */
        0x110E0u, /* cam_cc_tfe_1_main_fast_ahb_clk */
        0x110E4u, /* cam_cc_tfe_1_bayer_fast_ahb_clk */
    };
    static const ULONG kFrontBranches2[] = {
        0x1007Cu, /* cam_cc_csi3phytimer_clk */
        0x10080u, /* cam_cc_csiphy3_clk */
        0x10020u, /* cam_cc_csid_csiphy_rx_clk */
        0x112D8u, /* cam_cc_csid_clk */
        0x11118u, /* cam_cc_tfe_2_main_clk */
        0x11128u, /* cam_cc_camnoc_rt_tfe_2_main_clk */
        0x1112Cu, /* cam_cc_tfe_2_bayer_clk */
        0x1113Cu, /* cam_cc_camnoc_rt_tfe_2_bayer_clk */
        0x11148u, /* cam_cc_tfe_2_main_fast_ahb_clk */
        0x1114Cu, /* cam_cc_tfe_2_bayer_fast_ahb_clk */
    };
    const ULONG *front_branches = use_tfe2 ? kFrontBranches2 : (use_tfe1 ? kFrontBranches1 : kFrontBranches0);
    for (ULONG i = 0; i < RTL_NUMBER_OF(kFrontBranches0) && NT_SUCCESS(status); i++) {
        if (crm_order && !force_rt_on && (front_branches[i] == 0x112D8u || front_branches[i] == 0x11030u ||
                          front_branches[i] == 0x11040u || front_branches[i] == 0x11044u ||
                          front_branches[i] == 0x11054u || front_branches[i] == 0x110B0u ||
                          front_branches[i] == 0x110C0u || front_branches[i] == 0x110C4u ||
                          front_branches[i] == 0x110D4u)) {
            continue;
        }
        status = EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Camcc, front_branches[i], FALSE);
    }
    if (NT_SUCCESS(status)) status = EnableRcg(saves, &save_cnt, RTL_NUMBER_OF(saves), mclkcc, 0x401Cu, 1u, FALSE);
    if (NT_SUCCESS(status)) status = EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), mclkcc, 0x4034u, FALSE);
    if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;

    /* Apply MNOC static QoS (matches qcom-cam/cpas.c CamMnocQos) and ensure CPAS RT Q-channel is open */
    if (do_mnoc_pre && gIcpBus.Cpas && gIcpBus.RefCount <= 1u) {
        Wr32(gIcpBus.Cpas, 0xECu, 0u);
        Wr32(gIcpBus.Cpas, 0xF4u, 0u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 0u, 20000u);
        (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 0u, 20000u);
    }
    {
        PLATFORM_LOCK_GUARD guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&guard, FALSE))) {
            if (do_mnoc_byp) {
                static const ULONG kHfQosOffs[2] = { 0x29008u, 0x2A008u };
                for (ULONG i = 0; i < 2u; i++) {
                    ULONG orig = Rd32(mnoc, kHfQosOffs[i]);
                    ULONG bypv = orig & ~0x00000078u;
                    if (orig != bypv) SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), mnoc, kHfQosOffs[i], bypv);
                }
            } else if (!do_skip_mnoc) {
                for (ULONG i = 0; i < RTL_NUMBER_OF(CamMnocQosRegs); i++) {
                    ULONG off = CamMnocQosRegs[i];
                    ULONG orig = Rd32(mnoc, off);
                    ULONG reqv = CamMnocQosValue(i, orig);
                    if (orig != reqv) SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), mnoc, off, reqv);
                }
            }
            reply->MnocHf0Qos = Rd32(mnoc, 0x29008u);
            reply->MnocHf1Qos = Rd32(mnoc, 0x2A008u);
            reply->MnocHf0Regs[0] = Rd32(mnoc, 0x29000u);
            reply->MnocHf0Regs[1] = Rd32(mnoc, 0x29004u);
            reply->MnocHf0Regs[2] = Rd32(mnoc, 0x2900Cu);
            reply->MnocHf0Regs[3] = Rd32(mnoc, 0x29010u);
            reply->MnocHf1Regs[0] = Rd32(mnoc, 0x2A000u);
            reply->MnocHf1Regs[1] = Rd32(mnoc, 0x2A004u);
            reply->MnocHf1Regs[2] = Rd32(mnoc, 0x2A00Cu);
            reply->MnocHf1Regs[3] = Rd32(mnoc, 0x2A010u);
            {
                static const ULONG kQosExtOffs[5] = { 0x18u, 0x20u, 0x24u, 0x40u, 0x48u };
                for (ULONG i = 0; i < 5u; i++) {
                    reply->MnocHf0Ext[i] = Rd32(mnoc, 0x29000u + kQosExtOffs[i]);
                    reply->MnocHf1Ext[i] = Rd32(mnoc, 0x2A000u + kQosExtOffs[i]);
                }
            }
            reply->MnocSfRegs[0]  = Rd32(mnoc, 0x37000u);
            reply->MnocSfRegs[1]  = Rd32(mnoc, 0x37004u);
            reply->MnocSfRegs[2]  = Rd32(mnoc, 0x37008u);
            reply->MnocSfRegs[3]  = Rd32(mnoc, 0x3700Cu);
            reply->MnocSfRegs[4]  = Rd32(mnoc, 0x37010u);
            (VOID)PlatformLockRelease(&guard);
        }
    }
    if (do_s1pt && !rx_only && s1_pt_pa != 0ULL) {
        ISP_SMMU_STAGE1_REQ s1_req = {
            sizeof(s1_req),
            DADA_SMMU_BROKER_VERSION,
            1u,
            0x1C00u,
            0x0300u | (do_s1mask3 ? 0x0003u : 0x0000u),
            0x00000001u,
            0x0A5F0027u,
            do_s1nc ? 0x0080201Cu : 0x0080351Cu,
            s1_pt_pa
        };
        ISP_SMMU_STAGE1_REPLY s1_rep;
        RtlZeroMemory(&s1_rep, sizeof(s1_rep));
        NTSTATUS s1_st = ConfigureSmmuStage1(&s1_req, &s1_rep);
        reply->SmmuRouteStatus = (ULONG)s1_st;
        reply->SmmuS1Bank = s1_rep.bank;
        reply->SmmuS1CbOff = s1_rep.cb_offset;
        for (ULONG i = 0u; i < 4u; i++) reply->SmmuCb4Regs[i] = s1_rep.cb4_regs[i];
        if (!NT_SUCCESS(s1_st)) {
            status = s1_st;
            goto cleanup;
        }
        smmu_s1_active = TRUE;
    } else if (do_altcb) {
        NTSTATUS rst = SetSmmuCameraRoute(0x1C00u, 0x00000001u, &smmu_route_orig);
        reply->SmmuRouteStatus = (ULONG)rst;
        if (NT_SUCCESS(rst)) smmu_route_changed = TRUE;
    }
    if (do_waitsafe) {
        DADA_ISP_CORE_STATE wst = {0};
        NTSTATUS wret = ScmCall(0xC2001503ULL, 0x2u, 2ULL, 0ULL, 0ULL, &wst);
        reply->ScmIoStatus = NT_SUCCESS(wret) ? 0x00000001u : (ULONG)(wst.ScmStatus ? wst.ScmStatus : (LONG)wret);
    }
    if (gIcpBus.Cpas) {
        if ((do_mnoc_pre && gIcpBus.RefCount <= 1u) || !(Rd32(gIcpBus.Cpas, 0xF0u) & 1u)) {
            if (!do_mnoc_pre && gIcpBus.RefCount <= 1u) {
                Wr32(gIcpBus.Cpas, 0xECu, 0u);
                Wr32(gIcpBus.Cpas, 0xF4u, 0u);
                (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 0u, 20000u);
                (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 0u, 20000u);
            }
            SleepUs(10u);
            Wr32(gIcpBus.Cpas, 0xECu, 1u);
            Wr32(gIcpBus.Cpas, 0xF4u, 1u);
            (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 1u, 20000u);
            (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 1u, 20000u);
            gIcpBus.CpasBusOn = TRUE;
        }
        reply->CpasRtStatus = Rd32(gIcpBus.Cpas, 0xF0u);
    }
    if (camnoc_ro && (reply->CpasRtStatus & 1u)) {
        reply->NocRtSenseAfterQch = Rd32(camnoc_ro, 0x0300u);
    }
    if (do_sbmclr && (reply->CpasRtStatus & 1u)) {
        PUCHAR camnoc_rw = MapMmio(0x0AD90000ULL, 0x1000u, FALSE);
        if (camnoc_rw) {
            Wr32(camnoc_rw, 0x0018u, 1u);
            Wr32(camnoc_rw, 0x0280u, 7u);
            Wr32(camnoc_rw, 0x0240u, 3u);
            Wr32(camnoc_rw, 0x0008u, 1u);
            MmUnmapIoSpace(camnoc_rw, 0x1000u);
        }
    }
    if (do_scm_qos || do_rdi_qos) {
        DADA_ISP_CORE_STATE qst = {0};
        NTSTATUS qret = ScmCall(0x4200180AULL, 0x83u, 0, 0, 0, &qst);
        reply->ScmQosRet = NT_SUCCESS(qret) ? 0x00000001u : (ULONG)(qst.ScmStatus ? qst.ScmStatus : (LONG)qret);
    }
    if (do_rdi_qos) {
        PHYSICAL_ADDRESS qlow = {0}, qhigh = {0}, qbound = {0};
        qhigh.QuadPart = 0xFFFF0000ULL;
        PULONG qbuf = (PULONG)MmAllocateContiguousMemorySpecifyCache(4096u, qlow, qhigh, qbound, MmNonCached);
        if (qbuf) {
            PHYSICAL_ADDRESS qpa = MmGetPhysicalAddress(qbuf);
            RtlZeroMemory(qbuf, 4096u);
            CamScmRdiEncode(qbuf);
            KeMemoryBarrier();
            DADA_ISP_CORE_STATE rqst = {0};
            NTSTATUS rqret = ScmCall(0x4200180AULL, 0x83u, 1u, (ULONGLONG)qpa.QuadPart, CAM_SCM_RDI_BYTES, &rqst);
            reply->ScmRdiQosRet = NT_SUCCESS(rqret) ? 0x00000001u : (ULONG)(rqst.ScmStatus ? rqst.ScmStatus : (LONG)rqret);
            MmFreeContiguousMemorySpecifyCache(qbuf, 4096u, MmNonCached);
        } else {
            reply->ScmRdiQosRet = (ULONG)STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    /* Step 5: Release OVX9100 reset + verify Chip ID 0x5650 + program init & mode registers over CCI0 M1 */
    reply->Step = 5u;
    TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 90u, 0x204u);
    TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 115u, 4u);
    TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 116u, 4u);
    SleepMs(2u);
    TlmmClaimPin(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 6u, 0x203u);
    SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 6u * 0x1000u + 4u, 2u);
    SleepMs(10u);

    /* Reset & configure CCI0 M1 */
    Wr32(cci, 0xC08u, 0x01000000u);
    Wr32(cci, 0xC00u, 1u);
    Wr32(cci, 4u, 0x3F001u);
    status = PollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
    if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
    Wr32(cci, 0xC08u, 0x61FFF000u);
    Wr32(cci, 0xC00u, 1u);
    Wr32(cci, 0x200u, (0x26u << 16) | 0x38u);
    Wr32(cci, 0x204u, (0x28u << 16) | 0x28u);
    Wr32(cci, 0x208u, (0x16u << 16) | 0x23u);
    Wr32(cci, 0x20Cu, 0x3Eu);
    Wr32(cci, 0x210u, 0x63u);

    /* Verify OVX9100 Chip ID 0x5650 */
    {
        ULONG lvl = Rd32(cci, 0x21Cu);
        if (lvl <= 16u) while (lvl--) (VOID)Rd32(cci, 0x218u);
        uint32_t words[5] = {0};
        ULONG cnt = DadaCciEncodeRead16(0x10u, 0x300Au, 2u, words);
        for (ULONG i = 0; i < cnt; i++) Wr32(cci, 0x510u, words[i]);
        Wr32(cci, 0x500u, cnt);
        Wr32(cci, 8u, 4u);
        status = PollReg(cci, 0xC0Cu, 0x00001000u, 0x00001000u, 50000u);
        if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
        ULONG raw = Rd32(cci, 0x218u);
        reply->SensorChipId = (((raw >> 8) & 0xFFu) << 8) | ((raw >> 16) & 0xFFu);
        if (reply->SensorChipId != 0x5650u) {
            status = STATUS_REVISION_MISMATCH;
            goto cleanup;
        }
    }

    /* Write OVX9100 initSettings + modeSettings */
    const ULONG cfg_count = (ULONG)hdr->init_count + hdr->mode_count;
    for (ULONG i = 0; i < cfg_count; i++) {
        status = Cci0M1WriteByte(cci, 0x10u, entries[i].addr, entries[i].val);
        if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
        reply->RegsWritten++;
        if (entries[i].delay_ms) SleepMs(entries[i].delay_ms);
        else if (entries[i].addr == 0x0103u && entries[i].val == 1u) SleepMs(5u);
    }
    if (force_dt_2b) {
        status = Cci0M1WriteByte(cci, 0x10u, 0x4684u, 0x2Bu);
        if (NT_SUCCESS(status) && do_init_4680) {
            status = Cci0M1WriteByte(cci, 0x10u, 0x4680u, 0x11u);
            if (NT_SUCCESS(status)) reply->RegsWritten++;
        }
        if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
        reply->RegsWritten++;
    }

    /* Step 6: Verify CSID0/TFE0 versions, reset CSID0, configure CSIPHY3 (C-PHY 3-trio) */
    reply->Step = 6u;
    if (camnoc_ro && (reply->CpasRtStatus & 1u)) {
        reply->NocRtSenseAfterSensor = Rd32(camnoc_ro, 0x0300u);
    }
    reply->CsidVersion = Rd32(csid, 0u);
    reply->TfeVersion  = Rd32(tfe, 0u);
    if (reply->CsidVersion != 0x30000006u || reply->TfeVersion != 0x10000000u) {
        status = STATUS_REVISION_MISMATCH;
        goto cleanup;
    }
    status = ResetCsid0(csid);
    if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;

    {
        ULONG lanes = CamCphyLaneMask(0x210u, 3u);
        ULONG eff_mbps = in_req.DataRateMbps ? in_req.DataRateMbps : ((hdr->data_rate_mbps * 228u + 50u) / 100u);
        ULONGLONG rate_bps = (ULONGLONG)eff_mbps * 1000000ULL;
        ULONG r_idx = 0u;
        for (; r_idx < RTL_NUMBER_OF(PhyRates); r_idx++) {
            if (rate_bps <= PhyRates[r_idx].Bandwidth) break;
        }
        if (r_idx >= RTL_NUMBER_OF(PhyRates)) r_idx = RTL_NUMBER_OF(PhyRates) - 1u;
        reply->PhyRateIndex = r_idx;
        ULONG settle = in_req.SettleCount ? in_req.SettleCount : hdr->settle_cnt;

        Wr32(phy, 0x1014u, 0u);
        WritePhyTable(phy, PhyReset, RTL_NUMBER_OF(PhyReset), 0u);
        Wr32(phy, 0x1014u, lanes);
        phy_on = TRUE;
        Wr32(phy, 0x01E0u, Rd32(phy, 0x01E0u) & ~0x101u);
        Wr32(phy, 0x01E4u, Rd32(phy, 0x01E4u) & ~0x101u);
        WritePhyTable(phy, PhyCommon, RTL_NUMBER_OF(PhyCommon), 0u);
        WritePhyTable(phy, PhyRates[r_idx].Registers, PhyRates[r_idx].Count, settle);
        WritePhyTable(phy, PhyCphy, RTL_NUMBER_OF(PhyCphy), settle);
        WritePhyTable(phy, PhyResetExit, RTL_NUMBER_OF(PhyResetExit), 0u);
        for (ULONG i = 0; i < 22u; i++) Wr32(phy, 0x102Cu + 4u * i, 0u);
        Wr32(phy, 0x1014u, lanes);
    }

    /* Step 7: Configure CSID0 (PHY_NUM_SEL=4 for CSIPHY3, C-PHY 3-trio, RDI0 RAW10) + optional TFE0 WM23 DMA */
    reply->Step = 7u;
    Wr32(csid, 0x88u, 0u); Wr32(csid, 0x98u, 0u); Wr32(csid, 0xA8u, 0u);
    Wr32(csid, 0xB8u, 0u); Wr32(csid, 0xC8u, 0u); Wr32(csid, 0x118u, 0u);
    Wr32(csid, 0x8Cu, MAXULONG); Wr32(csid, 0x9Cu, MAXULONG); Wr32(csid, 0xACu, MAXULONG);
    Wr32(csid, 0xBCu, MAXULONG); Wr32(csid, 0xCCu, MAXULONG); Wr32(csid, 0x11Cu, MAXULONG);
    Wr32(csid, 0x14u, 1u);
    Wr32(csid, 0x400u, 0x01402102u); /* C-PHY (bit 24) | CSIPHY3 (4<<20) | lanes 0,1,2 (0x210) | 3 lanes (2) */
    ULONG rx_cfg1 = 0x41u;
    if (do_epd) rx_cfg1 |= 0x100u;
    if (do_vc_mode) rx_cfg1 |= 0x04u;
    if (do_eotp) rx_cfg1 |= 0x200u;
    Wr32(csid, 0x404u, rx_cfg1);
    Wr32(csid, 0x408u, (target_vc << 26) | (target_dt << 20) | (target_vc << 15) | (target_vc << 10) | (target_dt << 4) | 7u);

    /* Configure CSID0 RDI0 path so MeasuredSize (+0xE94) is always computed */
    const ULONG eff_width = even_only ? 192u : width;
    const ULONG eff_height = (even_only && do_vcrop16) ? 16u : height;
    const ULONG eff_stride = even_only ? (do_stride_256 ? 256u : 512u) : stride;
    const ULONG eff_frame_bytes = even_only ? ((eff_stride * eff_height + 0xFFu) & ~0xFFu) : frame_bytes;
    const BOOLEAN use_mipi_pack_wm = (!frame_mode && !even_only);
    ULONG csid_cfg1 = use_mipi_pack_wm
        ? (0x1990u | (no_pix_store ? 0u : 1u))
        : ((no_pix_store ? 0x8010u : 0x8011u) | (even_only ? 0x80u : 0u));
    if ((even_only && do_vcrop16) || do_vcrop) csid_cfg1 |= (1u << 8) | (1u << 14); /* crop_v_en | early_eof_en */
    Wr32(csid, 0xE0Cu, 0u);
    Wr32(csid, 0xE10u, csid_cfg1);
    Wr32(csid, 0xE14u, no_pix_store ? 0u : 0x09u);
    Wr32(csid, 0xE48u, 0u); Wr32(csid, 0xE4Cu, 1u); Wr32(csid, 0xE50u, 1u); Wr32(csid, 0xE54u, 0u);
    Wr32(csid, 0xE58u, do_hcrop_inv ? (eff_width - 1u) : ((eff_width - 1u) << 16));
    Wr32(csid, 0xE5Cu, (eff_height - 1u) << 16);
    Wr32(csid, 0xE60u, 0u); Wr32(csid, 0xE64u, 0u); Wr32(csid, 0xE68u, 0u); Wr32(csid, 0xE6Cu, 0u);
    Wr32(csid, 0xE88u, 3u);
    Wr32(csid, 0xE8Cu, (eff_height << 16) | eff_width);

    if (!rx_only) {
        const ULONG dec_fmt = do_pay_fmt ? 0xFu : 0x2u;
        Wr32(csid, 0xE00u, 0x80000260u | (dec_fmt << 12) | (target_vc << 22) | (target_dt << 16));
        Wr32(tfe, 0x80u, 0u);
        Wr32(tfe, 0x818u, do_ctxt1 ? MAXULONG : 0u);
        Wr32(tfe, 0x81Cu, do_ctxt1 ? MAXULONG : 0u);
        Wr32(tfe, 0x84u, MAXULONG); Wr32(tfe, 0x7Cu, 1u);
        Wr32(tfe, 0x820u, MAXULONG); Wr32(tfe, 0x824u, MAXULONG); Wr32(tfe, 0x830u, 1u);
        Wr32(tfe, 0x808u, 0x07FFFFFFu);
        Wr32(tfe, 0x924u, 0u);
        Wr32(tfe, 0x858u, ubwc_zero ? 0u : (do_ubwc1026 ? 0x1026u : 0x1036u));
        Wr32(tfe, 0x240Cu, frame_mode ? 0xFFFFu : ((eff_height << 16) | (use_mipi_pack_wm ? eff_width : (240u / 16u))));
        Wr32(tfe, 0x2410u, 0u);
        Wr32(tfe, 0x2414u, frame_mode ? 0xFFFFu : eff_stride);
        Wr32(tfe, 0x2418u, use_mipi_pack_wm ? 0x0Cu : 0u);
        Wr32(tfe, 0x2408u, frame_mode ? 0u : (ULONG)(eff_frame_bytes >> 8));
        Wr32(tfe, 0x2428u, 0u);
        Wr32(tfe, 0x247Cu, do_noscid ? 0u : (11u << 8));
        Wr32(tfe, 0x2430u, 0u); Wr32(tfe, 0x2434u, 1u); Wr32(tfe, 0x2438u, 0u); Wr32(tfe, 0x243Cu, 1u);
        Wr32(tfe, 0x2460u, (frame_mode || use_mipi_pack_wm || do_prefetch) ? 1u : 0u);
        Wr32(tfe, 0x2464u, (frame_mode || use_mipi_pack_wm || do_prefetch) ? MAXULONG : eff_frame_bytes);
        Wr32(tfe, 0x1ECu, 3u); /* Enable TFE top debug status (0x1BC splitter_to_bus) */
        Wr32(tfe, 0x2468u, 0u); Wr32(tfe, 0x2470u, 0u); Wr32(tfe, 0x2478u, do_ctxt1 ? 1u : 0u);
        if (!do_rdi_only) {
            if (prime_tfe) {
                SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tfe, 0x928u, 0u);
                Wr32(tfe, 0x2400u, 0x10001u);
            }
            Wr32(tfe, 0x2404u, (ULONG)(tfe_dma_addr >> 8));
            Wr32(tfe, 0x2400u, (frame_mode || prime_tfe) ? 0x10001u : 1u);
            dma_on = TRUE;
        }
        Wr32(csid, 0x28u, do_shdrm ? 0x11u : 0u);
        Wr32(csid, 0xE04u, 1u);
        Wr32(csid, 0x18u, 0x100u);
        Wr32(csid, 0x1Cu, 0x100u);
        Wr32(csid, 0x20u, 1u);
        if (prime_tfe && !do_rdi_only) {
            SleepUs(10u);
            Wr32(tfe, 0x2404u, (ULONG)(tfe_dma_addr >> 8));
            Wr32(csid, 0x18u, 0x100u);
            Wr32(csid, 0x1Cu, 0x100u);
            Wr32(csid, 0x20u, 1u);
        }
    } else {
        Wr32(csid, 0xE04u, 0u);
        Wr32(csid, 0xE00u, Rd32(csid, 0xE00u) & ~0x80000000u);
    }
    rx_on = TRUE;

    /* Step 8: Write OVX9100 streamOn registers and wait for frame / packets */
    if (do_tbu_atos && hftbu_ro && tfe_dma_addr) {
        PLATFORM_LOCK_GUARD atos_guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&atos_guard, TRUE))) {
            ULONGLONG page = tfe_dma_addr & ~0xFFFULL;
            ULONGLONG s0 = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x410u));
            ULONGLONG s1 = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x418u));
            ULONGLONG s2 = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x450u));
            if (!((s0 | s1) & 1ULL) && !READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x448u)) &&
                !(s2 & 1ULL) && !READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC10u)) &&
                !READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC20u))) {
                ULONGLONG orig[3];
                for (ULONG i = 0; i < 3u; i++) orig[i] = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x430u + i * 8u));
                WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x410u), s0 | 1ULL);
                ULONGLONG dl = KeQueryInterruptTime() + 10000ULL;
                while ((READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x418u)) & 1ULL) == 0ULL && KeQueryInterruptTime() < dl) SleepUs(1u);
                if (READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x418u)) & 1ULL) {
                    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x430u), 0u);     /* 0x1C00 & 0x3FF */
                    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x438u), 0x409u); /* Write access */
                    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x440u), page);
                    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x448u), 1ULL);
                    ULONGLONG adl = KeQueryInterruptTime() + 10000ULL;
                    reply->HfTbuAtosStatus = (ULONG)STATUS_IO_TIMEOUT;
                    do {
                        ULONGLONG sr = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x450u));
                        ULONGLONG par = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x458u));
                        reply->HfTbuAtosPar = par;
                        if (par & 1ULL) { reply->HfTbuAtosStatus = (ULONG)STATUS_DATA_ERROR; break; }
                        if (sr & 1ULL) {
                            reply->HfTbuAtosStatus = ((par >> 12) == page) ? 1u : (ULONG)STATUS_DATA_ERROR;
                            break;
                        }
                        SleepUs(1u);
                    } while (KeQueryInterruptTime() < adl);
                    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x448u), 0ULL);
                    for (ULONG i = 0; i < 3u; i++) WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x430u + i * 8u), orig[i]);
                } else {
                    reply->HfTbuAtosStatus = (ULONG)STATUS_DEVICE_BUSY;
                }
                WRITE_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x410u), s0);
                ULONGLONG rdl = KeQueryInterruptTime() + 10000ULL;
                while ((READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0x418u)) & 1ULL) != 0ULL && KeQueryInterruptTime() < rdl) SleepUs(1u);
            } else {
                reply->HfTbuAtosStatus = (ULONG)STATUS_DEVICE_BUSY;
            }
            (VOID)PlatformLockRelease(&atos_guard);
        }
    }
    if (camnoc_ro && (reply->CpasRtStatus & 1u)) {
        reply->NocRtErrVldBefore  = Rd32(camnoc_ro, 0x0010u);
        reply->NocRtSbmStatBefore = Rd32(camnoc_ro, 0x0248u);
        reply->NocRtSenseBefore   = Rd32(camnoc_ro, 0x0300u);
        reply->NocRtSenseAfterWm  = reply->NocRtSenseBefore;
        reply->NocRt4MaxWrBefore  = Rd32(camnoc_ro, 0x5220u);
    }
    if (mdptbu_ro) {
        reply->MdpTbuId    = Rd32(mdptbu_ro, 0x000u);
        reply->MdpTbuStat0 = Rd32(mdptbu_ro, 0xC00u);
        reply->MdpTbuStat1 = Rd32(mdptbu_ro, 0xC08u);
    }
    if (sftbu_ro) {
        reply->SfTbuId    = Rd32(sftbu_ro, 0x000u);
        reply->SfTbuStat0 = Rd32(sftbu_ro, 0xC00u);
        reply->SfTbuStat1 = Rd32(sftbu_ro, 0xC08u);
    }
    reply->Step = 8u;
    const ULONG on_base = cfg_count;
    for (ULONG i = 0; i < hdr->on_count; i++) {
        status = Cci0M1WriteByte(cci, 0x10u, entries[on_base + i].addr, entries[on_base + i].val);
        if (NT_SUCCESS(status) && force_hf && gTopPower.Gcc) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            (VOID)EnableBranch(saves, &save_cnt, RTL_NUMBER_OF(saves), gTopPower.Gcc, 0x26014u, TRUE);
            (VOID)PlatformLockRelease(&gcc_guard);
        }
    }
    if (!NT_SUCCESS(status)) goto cleanup;
        reply->RegsWritten++;
    }
    stream_on = TRUE;

    const ULONGLONG start_ts = KeQueryInterruptTime();
    const ULONGLONG deadline = start_ts + (ULONGLONG)timeout_ms * 10000ULL;
    BOOLEAN mid_cleared = FALSE;
    reply->HfTbuStat1And = MAXULONG;
    reply->HfTbuStat1Or  = 0u;
    status = STATUS_IO_TIMEOUT;
    while (KeQueryInterruptTime() < deadline) {
        reply->CsidIrq   |= Rd32(csid, 0x84u);
        reply->CsidRxIrq |= Rd32(csid, 0xB4u);
        reply->TfeIrq    |= Rd32(tfe, 0x88u);
        reply->TfeBusIrq |= Rd32(tfe, 0x828u);
        reply->Packets    = Rd32(csid, 0x440u);
        reply->MeasuredSize = Rd32(csid, 0xE94u);
        if (do_cap_fe && !mid_cleared && (KeQueryInterruptTime() - start_ts) >= 2000000ULL) {
            Wr32(csid, 0xBCu, MAXULONG);
            Wr32(csid, 0x14u, 1u);
            mid_cleared = TRUE;
        }
        if (mid_cleared) {
            reply->CsidRxIrqMid |= Rd32(csid, 0xB4u);
        }
        if (camnoc_ro && (reply->CpasRtStatus & 1u) && reply->NocRtSampleCount < 16u) {
            /* Record only state transitions so 16 slots span the whole frame window */
            const ULONG s_sense = Rd32(camnoc_ro, 0x0300u);
            const ULONG s_vld   = Rd32(camnoc_ro, 0x0010u);
            const ULONG s_maxwr = Rd32(camnoc_ro, 0x5220u);
            const ULONG s_sbm   = Rd32(camnoc_ro, 0x0248u);
            const ULONG s_wm    = Rd32(tfe, 0x2480u);
            const ULONG last    = reply->NocRtSampleCount ? reply->NocRtSampleCount - 1u : 0u;
            if (reply->NocRtSampleCount == 0u ||
                s_sense != reply->NocRtSenseSamples[last] || s_vld != reply->NocRtErrVldSamples[last] ||
                s_maxwr != reply->NocRt4MaxWrSamples[last] || s_sbm != reply->NocRtSbmSamples[last] ||
                s_wm != reply->TfeWmStatusSamples[last]) {
                const ULONG si = reply->NocRtSampleCount++;
                reply->NocRtSenseSamples[si]  = s_sense;
                reply->NocRtErrVldSamples[si] = s_vld;
                reply->NocRt4MaxWrSamples[si] = s_maxwr;
                reply->NocRtSbmSamples[si]    = s_sbm;
                reply->TfeWmStatusSamples[si] = s_wm;
                if ((s_vld & 1u) && reply->NocRtErrFirstSample == MAXULONG) {
                    reply->NocRtErrFirstSample = si;
                }
            }
        }
        if (hftbu_ro) {
            ULONG st1 = Rd32(hftbu_ro, 0xC08u);
            reply->HfTbuStat1And  &= st1;
            reply->HfTbuStat1Or   |= st1;
            reply->HfTbuPort0Peak |= READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC10u));
            reply->HfTbuPort1Peak |= READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC20u));
        }
        if (rx_only) {
            if (reply->Packets >= 100u && (!do_cap_fe || mid_cleared)) {
                status = STATUS_SUCCESS;
                break;
            }
        } else {
            if (reply->TfeBusIrq & 0x00010000u) {
                status = STATUS_SUCCESS;
                break;
            }
            if (Rd32(tfe, 0x868u) || Rd32(tfe, 0x870u)) {
                status = STATUS_DATA_ERROR;
                break;
            }
        }
        if (do_tightpoll && (KeQueryInterruptTime() - start_ts) < 1200000ULL) {
            KeStallExecutionProcessor(5u);
        } else {
            SleepMs(2u);
        }
    }
    /* Capture final counters */
    reply->CsidIrq        |= Rd32(csid, 0x84u);
    reply->CsidRxIrq      |= Rd32(csid, 0xB4u);
    reply->CsidRdi0Irq    |= Rd32(csid, 0x114u);
    reply->TfeIrq         |= Rd32(tfe, 0x88u);
    reply->TfeBusIrq      |= Rd32(tfe, 0x828u);
    reply->Packets         = Rd32(csid, 0x440u);
    reply->MeasuredSize    = Rd32(csid, 0xE94u);
    reply->CsidUnmapLong0  = Rd32(csid, 0x410u);
    reply->CsidShortPkt    = Rd32(csid, 0x418u);
    reply->CsidShortPkt1   = Rd32(csid, 0x41Cu);
    reply->CsidLongPkt     = Rd32(csid, 0x420u);
    reply->CsidLongPkt1    = Rd32(csid, 0x424u);
    reply->CsidCphyPkt     = Rd32(csid, 0x42Cu);
    reply->CsidRdi0Err     = Rd32(csid, 0xE44u);
    reply->CsidRdi0Camif1  = Rd32(csid, 0xE40u);
    reply->CsidRdi0RupAup  = Rd32(csid, 0xE3Cu);
    reply->CsidRdi0FrameId = Rd32(csid, 0xF04u);
    reply->CsidRdi0Measure1 = Rd32(csid, 0xE98u);
    reply->CsidDebugViol   = Rd32(csid, 0x3D4u);
    reply->CsidRdi0Cfg0    = Rd32(csid, 0xE00u);
    reply->CsidRdi0Cfg1    = Rd32(csid, 0xE10u);
    reply->CsidRdi0Status  = Rd32(csid, 0xE74u);
    reply->CsidRdi0Bytes   = Rd32(csid, 0xE24u);
    reply->CsidRdi0BytesPong = Rd32(csid, 0xE28u);
    reply->CsidRxIrq2      = Rd32(csid, 0xC4u);
    reply->TfeWmConsumed   = Rd32(tfe, 0x2490u);
    reply->TfeWmFrame      = Rd32(tfe, 0x2494u);
    reply->TfeWmFifo       = Rd32(tfe, 0x2498u);
    reply->TfeWmClient     = Rd32(tfe, 0x249Cu);
    reply->TfeOverflow     = Rd32(tfe, 0x868u);
    reply->TfeSizeErr      = Rd32(tfe, 0x870u);
    reply->TfeTopSplitter  = Rd32(tfe, 0x1BCu);
    reply->TfeBusIrq1      = Rd32(tfe, 0x82Cu);
    reply->TfeViolation    = Rd32(tfe, 0x864u);
    reply->TfeDebugTop     = Rd32(tfe, 0x8F4u);
    reply->TfePwrIso       = Rd32(tfe, 0x85Cu);
    reply->TfeWmBwLimit    = Rd32(tfe, 0x241Cu);
    reply->TfeWmStatus0    = Rd32(tfe, 0x2480u);
    reply->TfeWmStatus1    = Rd32(tfe, 0x2484u);
    if (gIcpBus.Cpas) {
        reply->CpasNrtStatus = Rd32(gIcpBus.Cpas, 0xF8u);
        reply->CpasCaps[0]   = Rd32(gIcpBus.Cpas, 0x08u);
        reply->CpasCaps[1]   = Rd32(gIcpBus.Cpas, 0xDCu);
        static const ULONG kCpasExtra[8] = { 0x00u, 0x04u, 0x0Cu, 0x10u, 0x14u, 0x18u, 0xECu, 0xF4u };
        for (ULONG i = 0; i < 8u; i++) reply->CpasExtra[i] = Rd32(gIcpBus.Cpas, kCpasExtra[i]);
    }
    if (gIcpBus.Crm) {
        static const ULONG kCrmOffs[7] = { 0x21Cu, 0x220u, 0x224u, 0x228u, 0x15Cu, 0x32CCu, 0x34DCu };
        for (ULONG i = 0; i < 7u; i++) reply->CrmCheck[i] = Rd32(gIcpBus.Crm, kCrmOffs[i]);
    }
    if (gTopPower.Gcc) {
        reply->GccHfAxiCbcr = Rd32(gTopPower.Gcc, 0x26014u);
        static const ULONG kGccDump[9] = { 0xA0004u, 0x26004u, 0x26008u, 0x2600Cu, 0x26010u, 0x26014u, 0x26024u, 0x26034u, 0x26000u };
        for (ULONG i = 0; i < 9u; i++) reply->GccRegs[i] = Rd32(gTopPower.Gcc, kGccDump[i]);
        static const ULONG kGccExtra[8] = { 0x26018u, 0x2601Cu, 0x26020u, 0x26028u, 0x2602Cu, 0x26030u, 0x26038u, 0x2603Cu };
        for (ULONG i = 0; i < 8u; i++) reply->Gcc26Extra[i] = Rd32(gTopPower.Gcc, kGccExtra[i]);
        for (ULONG i = 0; i < 10u; i++) reply->Gcc7dAfter[i] = Rd32(gTopPower.Gcc, kGcc7dOffs[i]);
    }
    if (gTopPower.Camcc) {
        reply->CamccRtAxiCbcr = Rd32(gTopPower.Camcc, 0x11300u);
        static const ULONG kCamccDump[16] = {
            0x11300u, 0x11310u, 0x112E8u, 0x112ECu, 0x11320u, 0x11324u, 0x1134Cu, 0x11350u,
            0x11004u, 0x11008u, 0x11030u, 0x11040u, 0x11044u, 0x11054u, 0x112D8u, 0x10020u
        };
        for (ULONG i = 0; i < 16u; i++) reply->CamccRegs[i] = Rd32(gTopPower.Camcc, kCamccDump[i]);
    }
    {
        PUCHAR crpmh = MapMmio(0x0BBF0000ULL, 0x1F00u, TRUE);
        if (crpmh) {
            static const ULONG kRpmhOffs[5] = { 0x0004u, 0x0014u, 0x0800u, 0x0810u, 0x0804u };
            for (ULONG i = 0; i < 5u; i++) reply->CamRpmh[i] = Rd32(crpmh, kRpmhOffs[i]);
            MmUnmapIoSpace(crpmh, 0x1F00u);
        }
    }
    if (camnoc_ro && (reply->CpasRtStatus & 1u)) {
        reply->NocRtMainCtl   = Rd32(camnoc_ro, 0x0008u);
        reply->NocRtErrVld    = Rd32(camnoc_ro, 0x0010u);
        reply->NocRtErrLog0   = Rd32(camnoc_ro, 0x0020u);
        reply->NocRtErrLog0Hi = Rd32(camnoc_ro, 0x0024u);
        reply->NocRtErrLog1   = Rd32(camnoc_ro, 0x0028u);
        reply->NocRtErrLog1Hi = Rd32(camnoc_ro, 0x002Cu);
        reply->NocRtErrLog2Lo = Rd32(camnoc_ro, 0x0030u);
        reply->NocRtErrLog2Hi = Rd32(camnoc_ro, 0x0034u);
        reply->NocRtErrLog3Lo = Rd32(camnoc_ro, 0x0038u);
        reply->NocRtErrLog3Hi = Rd32(camnoc_ro, 0x003Cu);
        reply->NocRtSbmStat   = Rd32(camnoc_ro, 0x0248u);
        reply->NocRtSbmExtra[0] = Rd32(camnoc_ro, 0x0240u);
        reply->NocRtSbmExtra[1] = Rd32(camnoc_ro, 0x0288u);
        reply->NocRtSbmExtra[2] = Rd32(camnoc_ro, 0x0290u);
        reply->NocRtSbmExtra[3] = gIcpBus.Cpas ? Rd32(gIcpBus.Cpas, 0x001Cu) : 0u;
        reply->NocRtSenseAfter = Rd32(camnoc_ro, 0x0300u);
        reply->NocRt0MaxWr    = Rd32(camnoc_ro, 0x4620u);
        reply->NocRt1MaxWr    = Rd32(camnoc_ro, 0x4820u);
        reply->NocRt2MaxWr    = Rd32(camnoc_ro, 0x4A20u);
        reply->NocRt4MaxWr    = Rd32(camnoc_ro, 0x5220u);
        static const ULONG kRt4Offs[8] = { 0x5200u, 0x5208u, 0x5210u, 0x5230u, 0x5234u, 0x5238u, 0x5240u, 0x5248u };
        for (ULONG i = 0; i < 8u; i++) reply->NocRt4Regs[i] = Rd32(camnoc_ro, kRt4Offs[i]);
        reply->NocRt4DynAttr  = Rd32(camnoc_ro, 0x5408u);
    }
    if (camnrt_ro && (reply->CpasNrtStatus & 1u)) {
        reply->NocNrtErrVld   = Rd32(camnrt_ro, 0x0010u);
    }
    if (do_mnoc_err) {
        PUCHAR mnoc_err_ro = MapMmio(0x01782000ULL, 0x3000u, TRUE);
        if (mnoc_err_ro) {
            static const ULONG kMnocErrOffs[18] = {
                0x0000u, 0x0004u, 0x0008u, 0x0010u,
                0x0020u, 0x0024u, 0x0028u, 0x002Cu,
                0x0030u, 0x0034u, 0x0038u, 0x003Cu,
                0x0200u, 0x0204u, 0x0240u, 0x0248u,
                0x2008u, 0x2088u
            };
            for (ULONG i = 0; i < 18u; i++) {
                reply->MnocErrRegs[i] = Rd32(mnoc_err_ro, kMnocErrOffs[i]);
            }
            MmUnmapIoSpace(mnoc_err_ro, 0x3000u);
        }
    }
    if (hftbu_ro) {
        reply->QtbCfgAfter[2] = Rd32(hftbu_ro, 0x018u);
        reply->QtbCfgAfter[3] = Rd32(hftbu_ro, 0x020u);
        reply->HfTbuId      = Rd32(hftbu_ro, 0x000u);
        reply->HfTbuStat0   = Rd32(hftbu_ro, 0xC00u);
        reply->HfTbuStat1   = Rd32(hftbu_ro, 0xC08u);
        reply->HfTbuPort0Ot = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC10u));
        reply->HfTbuPort1Ot = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + 0xC20u));
        static const ULONG kTbuOffs[8] = { 0x000u, 0x410u, 0x418u, 0x448u, 0x450u, 0x458u, 0xC10u, 0xC20u };
        reply->HfTbuTrace[0] = reply->HfTbuId;
        for (ULONG i = 1u; i < 8u; i++) reply->HfTbuTrace[i] = READ_REGISTER_ULONG64((volatile ULONG64 *)(hftbu_ro + kTbuOffs[i]));
    }
    if (mdptbu_ro) {
        static const ULONG kTbuOffs[8] = { 0x000u, 0x410u, 0x418u, 0x448u, 0x450u, 0x458u, 0xC10u, 0xC20u };
        reply->MdpTbuTrace[0] = Rd32(mdptbu_ro, 0x000u);
        for (ULONG i = 1u; i < 8u; i++) reply->MdpTbuTrace[i] = READ_REGISTER_ULONG64((volatile ULONG64 *)(mdptbu_ro + kTbuOffs[i]));
    }
    {
        PLATFORM_LOCK_GUARD guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
            const ULONG smmu_full_sz = 0x00100000u;
            PUCHAR smmu = MapMmio(DADA_APPS_SMMU_PHYS, smmu_full_sz, TRUE);
            if (smmu) {
                reply->SmmuCr0     = Rd32(smmu, 0x00u);
                reply->SmmuSacr    = Rd32(smmu, 0x10u);
                reply->SmmuGfsr    = Rd32(smmu, 0x48u);
                reply->SmmuGfsynr0 = Rd32(smmu, 0x50u);
                reply->SmmuGfsynr1 = Rd32(smmu, 0x54u);
                ULONG id0 = Rd32(smmu, 0x20u);
                ULONG id1 = Rd32(smmu, 0x24u);
                ULONG slots = id0 & 0xFFu;
                ULONG banks = id1 & 0xFFu;
                ULONG shift = (id1 & 0x80000000u) ? 16u : 12u;
                ULONG pages = 1u << (((id1 >> 28) & 7u) + 1u);
                ULONG cb_base = pages << shift;
                if (slots > 128u) slots = 128u;
                reply->SmmuMdpS2cr = MAXULONG;
                reply->SmmuAltIdBank = MAXULONG;
                for (ULONG i = 0; i < slots; i++) {
                    ULONG smr = Rd32(smmu, 0x800u + i * 4u);
                    if (!(smr & 0x80000000u)) continue;
                    ULONG sid = smr & 0x7FFFu;
                    ULONG mask = (smr >> 16) & 0x7FFFu;
                    ULONG s2cr = Rd32(smmu, 0xC00u + i * 4u);
                    if (((sid ^ 0x1C00u) & ~(mask | 0x3FFu)) == 0u) {
                        reply->Smmu1cMatches++;
                    }
                    if (sid >= 0x0800u && reply->SmmuDumpCount < 16u) {
                        ULONG d = reply->SmmuDumpCount++;
                        reply->SmmuDump[d][0] = i;
                        reply->SmmuDump[d][1] = smr;
                        reply->SmmuDump[d][2] = s2cr;
                        if (!(s2cr & 0x30000u)) {
                            ULONG bank = s2cr & 0xFFu;
                            ULONG cb_off = cb_base + (bank << shift);
                            if (bank < banks && cb_off + 4u <= smmu_full_sz) {
                                reply->SmmuDump[d][3] = Rd32(smmu, 0x1000u + bank * 4u);
                                reply->SmmuDump[d][4] = Rd32(smmu, cb_off);
                            }
                        }
                    }
                    if ((smr & 0x80007FFFu) == 0x80001C00u) {
                        reply->SmmuIfeS2cr = s2cr;
                        if (!(s2cr & 0x30000u)) {
                            ULONG bank = s2cr & 0xFFu;
                            ULONG cb_off = cb_base + (bank << shift);
                            if (bank < banks && cb_off + 0x70u <= smmu_full_sz) {
                                reply->SmmuCbCbar  = Rd32(smmu, 0x1000u + bank * 4u);
                                reply->SmmuCbSctlr = Rd32(smmu, cb_off);
                                reply->SmmuCbActlr = Rd32(smmu, cb_off + 0x04u);
                                reply->SmmuCbFsr   = Rd32(smmu, cb_off + 0x58u);
                                if (reply->SmmuCbFsr) {
                                    reply->SmmuCbFarLo   = Rd32(smmu, cb_off + 0x60u);
                                    reply->SmmuCbFsynr0  = Rd32(smmu, cb_off + 0x68u);
                                }
                            }
                        }
                    }
                    if (((sid ^ 0x0800u) & ~mask) == 0u && reply->SmmuMdpS2cr == MAXULONG) {
                        reply->SmmuMdpS2cr = s2cr;
                        if (!(s2cr & 0x30000u)) {
                            ULONG bank = s2cr & 0xFFu;
                            ULONG cb_off = cb_base + (bank << shift);
                            if (bank < banks && cb_off + 0x10u <= smmu_full_sz) {
                                reply->SmmuMdpSctlr = Rd32(smmu, cb_off);
                                reply->SmmuMdpActlr = Rd32(smmu, cb_off + 0x04u);
                            }
                        }
                    }
                    if (!(s2cr & 0x30000u)) {
                        ULONG bank = s2cr & 0xFFu;
                        ULONG cb_off = cb_base + (bank << shift);
                        if (bank < banks && bank != 0u && cb_off + 0x60u <= smmu_full_sz) {
                            ULONG cbar = Rd32(smmu, 0x1000u + bank * 4u);
                            ULONG sctlr = Rd32(smmu, cb_off);
                            if (((cbar >> 16) & 3u) == 1u && !(sctlr & 1u) && !(sctlr & 0x0FF00000u)) {
                                reply->SmmuAltIdCount++;
                                if (reply->SmmuAltIdBank == MAXULONG) {
                                    reply->SmmuAltIdBank = bank;
                                    reply->SmmuAltIdSctlr = sctlr;
                                }
                            }
                        }
                    }
                }
                reply->SmmuAnyFaultBank = MAXULONG;
                for (ULONG b = 0; b < banks; b++) {
                    ULONG cb_off = cb_base + (b << shift);
                    if (cb_off + 0x70u > smmu_full_sz) break;
                    ULONG fsr = Rd32(smmu, cb_off + 0x58u);
                    if (fsr & 0x7FFFFFFFu & ~0x400u) {
                        reply->SmmuAnyFaultBank   = b;
                        reply->SmmuAnyFaultFsr    = fsr;
                        reply->SmmuAnyFaultFarLo  = Rd32(smmu, cb_off + 0x60u);
                        reply->SmmuAnyFaultFsynr0 = Rd32(smmu, cb_off + 0x68u);
                        break;
                    }
                }
                MmUnmapIoSpace(smmu, smmu_full_sz);
            }
            (VOID)PlatformLockRelease(&guard);
        }
    }

cleanup:
    /* Step 9: Safe ordered stop (StreamOff -> Reset -> CSID/TFE/CSIPHY stop -> restore clocks/rails) */
    if (NT_SUCCESS(status)) reply->Step = 9u;
    if (stream_on && cci) {
        const ULONG off_base = (ULONG)hdr->init_count + hdr->mode_count + hdr->on_count;
        for (ULONG i = 0; i < hdr->off_count; i++) {
            (VOID)Cci0M1WriteByte(cci, 0x10u, entries[off_base + i].addr, entries[off_base + i].val);
        }
    }
    if (tlmm) {
        SaveWr32(saves, &save_cnt, RTL_NUMBER_OF(saves), tlmm, 6u * 0x1000u + 4u, 0u);
        if (stream_on) SleepMs(50u);
    }
    if (rx_on && csid) {
        Wr32(csid, 0xE04u, 0u);
        Wr32(csid, 0xE00u, Rd32(csid, 0xE00u) & ~0x80000000u);
    }
    if (dma_on && tfe) {
        Wr32(tfe, 0x2400u, 0u);
        (VOID)PollReg(tfe, 0x2400u, 1u, 0u, 50000u);
    }
    if (phy_on && phy) {
        Wr32(phy, 0x1014u, 0u);
    }
    if (rx_on && csid) {
        if (!NT_SUCCESS(PollReg(csid, 0xE74u, 1u, 1u, 50000u))) {
            (VOID)ResetCsid0(csid);
        }
    }
    if (camnoc_ro && (reply->CpasRtStatus & 1u)) {
        reply->NocRt4MaxWrAfterStop = Rd32(camnoc_ro, 0x5220u);
        if (gIcpBus.Cpas && gIcpBus.CpasBusOn && gIcpBus.RefCount <= 1u) {
            Wr32(gIcpBus.Cpas, 0xECu, 0u);
            Wr32(gIcpBus.Cpas, 0xF4u, 0u);
            (VOID)PollReg(gIcpBus.Cpas, 0xF0u, 1u, 0u, 50000u);
            (VOID)PollReg(gIcpBus.Cpas, 0xF8u, 1u, 0u, 50000u);
            gIcpBus.CpasBusOn = FALSE;
            reply->NocRt4MaxWrAfterBusOff = Rd32(camnoc_ro, 0x5220u);
        }
    }

    if (smmu_s1_active) {
        ISP_SMMU_STAGE1_REQ off_req = { sizeof(off_req), DADA_SMMU_BROKER_VERSION, 0u, 0x1C00u, 0u, 0u, 0u, 0u, 0ULL };
        ISP_SMMU_STAGE1_REPLY off_rep;
        RtlZeroMemory(&off_rep, sizeof(off_rep));
        (VOID)ConfigureSmmuStage1(&off_req, &off_rep);
        reply->SmmuS1FsrAfter = off_rep.cb_fsr;
        reply->SmmuS1FarLo = off_rep.cb_far_lo;
        reply->SmmuS1Fsynr0 = off_rep.cb_fsynr0;
        for (ULONG i = 0u; i < 4u; i++) reply->SmmuCb4Regs[i] = off_rep.cb4_regs[i];
        smmu_s1_active = FALSE;
    }
    if (smmu_route_changed) {
        (VOID)SetSmmuCameraRoute(0x1C00u, smmu_route_orig, NULL);
        smmu_route_changed = FALSE;
    }
    if (s1_pt_va) {
        if (s1_pt_mdl) IoFreeMdl(s1_pt_mdl);
        MmFreeContiguousMemorySpecifyCache(s1_pt_va, ISP_STAGE1_PT_BYTES, MmCached);
        s1_pt_va = NULL;
        s1_pt_mdl = NULL;
    }

    /* Inspect & optionally save captured RAW10 frame before freeing */
    if (frame_va) {
        if (frame_mdl) {
            KeFlushIoBuffers(frame_mdl, TRUE, TRUE);
        }
        KeMemoryBarrier();
        reply->FirstWord0 = *(const ULONG *)(dma_va + 0u);
        reply->FirstWord1 = *(const ULONG *)(dma_va + 4u);
        ULONG nz = 0u, even_nz = 0u, odd_nz = 0u;
        ULONG first_nz = MAXULONG, last_nz = 0u;
        for (ULONG i = 0; i < frame_bytes; i += 4u) {
            if (*(const ULONG *)(dma_va + i) != 0u) {
                nz += 4u;
                if (((dma_pa + (ULONGLONG)i) & 0x100ULL) == 0ULL) even_nz += 4u;
                else odd_nz += 4u;
                if (first_nz == MAXULONG) first_nz = i;
                last_nz = i + 4u;
            }
        }
        reply->NonZeroBytes = nz;
        reply->Even256NonZero = even_nz;
        reply->Odd256NonZero = odd_nz;
        reply->FirstNonZeroOff = first_nz;
        reply->LastNonZeroOff = last_nz;
        if (nz > 0u) {
            if (NT_SUCCESS(WriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\capture_raw10.bin", dma_va, frame_bytes))) {
                reply->FrameSavedOk = 1u;
            }
        }
        if (frame_mdl) IoFreeMdl(frame_mdl);
        MmFreeContiguousMemorySpecifyCache(frame_va, alloc_bytes, cache_type);
    }

    RestoreAllRegs(saves, save_cnt);
    if (gem_hf1) MmUnmapIoSpace(gem_hf1, 0x1000u);
    if (gem_hf0) MmUnmapIoSpace(gem_hf0, 0x1000u);
    if (throt_rt) MmUnmapIoSpace(throt_rt, 0x1000u);
    if (bus_acquired) {
        RpmhRestoreAll(gTopPower.Rsc, votes, vote_cnt);
        IcpBusRelease();
    }

    if (sftbu_ro)  MmUnmapIoSpace(sftbu_ro, 0x1000u);
    if (mdptbu_ro) MmUnmapIoSpace(mdptbu_ro, 0x1000u);
    if (hftbu_ro)  MmUnmapIoSpace(hftbu_ro, 0x1000u);
    if (camnrt_ro) MmUnmapIoSpace(camnrt_ro, 0x1000u);
    if (camnoc_ro) MmUnmapIoSpace(camnoc_ro, 0x9000u);
    if (mnoc)   MmUnmapIoSpace(mnoc, DADA_MNOC_SIZE);
    if (tfe)    MmUnmapIoSpace(tfe, DADA_TFE0_SIZE);
    if (csid)   MmUnmapIoSpace(csid, DADA_CSID0_SIZE);
    if (phy)    MmUnmapIoSpace(phy, DADA_CSIPHY3_SIZE);
    if (cci)    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
    if (mclkcc) MmUnmapIoSpace(mclkcc, DADA_CAM_MCLKCC_SIZE);
    if (tlmm)   MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
    ExFreePoolWithTag(reg_blob, 'fIsD');

    reply->NtStatus = status;
    InterlockedExchange(&gIspBusy, 0);
    return status;
}

VOID DadaIspCleanupAll(VOID) {
    gIcpBus.SmmuReady = FALSE;
    if (gCores[0].Booted || gCores[1].Booted) {
        DADA_ISP_BOOT_REPLY dummy;
        (VOID)DadaIspShutdownIcp(DADA_ISP_CORE_BOTH, &dummy);
    }
    for (ULONG i = 0; i < 2u; i++) {
        if (gCores[i].SharedVa) {
            MmFreeContiguousMemorySpecifyCache(gCores[i].SharedVa, DADA_HFI_SHARED_TOTAL_BYTES, MmNonCached);
            gCores[i].SharedVa = NULL;
            gCores[i].SharedPa.QuadPart = 0;
        }
    }
}

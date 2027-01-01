/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 PASSIVE_LEVEL CDSP PAS + Global_SYNC + RPMh/QMP loader
 * for Xiaomi 15 (dada, SM8750-AB / Hexagon V79 CDSP).
 *
 * Hardware contract verified against stock live.dtb + Android debugfs + vendor sun qcom_q6v5_pas.c:
 *  - Global_SYNC:   0x82600000 (1 MiB) -> HYP_MEM_PROTECT_ASSIGN HLOS(3) -> {HLOS(3), CDSP(30)} RW
 *  - AOSS QMP:      0x0C300000 -> "{class: image, res: load_state, name: cdsp, val: on}"
 *  - RPMh ARC:      xo.lvl (ON), cx.lvl (>=384 -> idx 7), mxc.lvl (>=384 -> idx 7), nsp.lvl (>=384 -> idx 7)
 *  - RPMh BCMs:     CO0, CE0, SN3, SN0, SH1, SH0, MC0
 *  - cdsp_dtb.mdt:  PAS 37 (0x25) -> 0x9EB00000 (512 KiB, span 0x8000)
 *  - cdsp.mdt:      PAS 18 (0x12) -> 0x9D200000 (25 MiB, span 0x1900000)
 */
#include "npu.h"
#include "../platform/lock.h"
#include "../platform/pkg_dir.h"

#define CMD_DB_PHYS             0x81C60000ULL
#define CMD_DB_SIZE             0x00020000u
#define CMD_DB_MAGIC            0x0C0330DBu

#define RSC_PHYS                0x16520000ULL
#define RSC_SIZE                0x00003000u
#define RSC_TCS_OFF             0x0D00u
#define RSC_TCS_STRIDE          0x02A0u
#define RSC_ACTIVE_TCS          3u
#define RSC_IRQ_ENABLE          0x00u
#define RSC_IRQ_STATUS          0x04u
#define RSC_IRQ_CLEAR           0x08u
#define RSC_AMC_ENABLE          (1u << 16)
#define RSC_AMC_TRIGGER         (1u << 24)
#define RSC_MSGID_WRITE_ACK     (8u | (1u << 8) | (1u << 16))
#define RSC_MSGID_READ_ACK      (8u | (1u << 8))
#define RSC_CMD_DONE            ((1u << 8) | (1u << 16))
#define BCM_TCS_UNVOTE          (1u << 30) /* commit=1, valid=0 */

#define QMP_PHYS                0x0C300000ULL
#define QMP_SIZE                0x00000400u
#define QMP_MAP_SIZE            0x00001000u
#define QMP_MAGIC               0x4D41494Cu
#define QMP_STATE_UP            0x0000FFFFu
#define QMP_MSG_LEN             64u
#define IPCC_SEND_ID            0x0Cu

#define CDSP_GLOBAL_SYNC_PHYS   0x82600000ULL
#define CDSP_GLOBAL_SYNC_SIZE   0x00100000u

#define CDSP_DTB_PAS_ID         37u
#define CDSP_DTB_MEM_PHYS       0x9EB00000ULL
#define CDSP_DTB_MEM_SIZE       0x00080000u

#define CDSP_MAIN_PAS_ID        18u
#define CDSP_MAIN_MEM_PHYS      0x9D200000ULL
#define CDSP_MAIN_MEM_SIZE      0x01900000u

#define MDT_TYPE_MASK           (7u << 24)
#define MDT_TYPE_HASH           (2u << 24)
#define MDT_RELOCATABLE         (1u << 27)
#define ELF_PT_LOAD             1u
#define CDSP_PAS_TAG            'pCsD'

#define BCM_TCS_CMD(x, y)       ((1u << 30) | (1u << 29) | (((x) & 0x3FFFu) << 14) | ((y) & 0x3FFFu))

#define QCOM_SCM_STD_FNID(s, c)  (0x42000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))
#define QCOM_SCM_FAST_FNID(s, c) (0xC2000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))

#define QCOM_SCM_FN_PAS_INIT_IMAGE      QCOM_SCM_STD_FNID(0x02u, 0x01u)
#define QCOM_SCM_FN_PAS_MEM_SETUP       QCOM_SCM_STD_FNID(0x02u, 0x02u)
#define QCOM_SCM_FN_PAS_AUTH_AND_RESET  QCOM_SCM_STD_FNID(0x02u, 0x05u)
#define QCOM_SCM_FN_PAS_SHUTDOWN        QCOM_SCM_STD_FNID(0x02u, 0x06u)
#define QCOM_SCM_FN_MP_ASSIGN           QCOM_SCM_STD_FNID(0x0Cu, 0x16u)
#define QCOM_SCM_FN_WAITQ_ACK           QCOM_SCM_STD_FNID(0x24u, 0x01u)
#define QCOM_SCM_FN_WAITQ_RESUME        QCOM_SCM_STD_FNID(0x24u, 0x02u)
#define QCOM_SCM_FN_WAITQ_GET_WQ_CTX    QCOM_SCM_FAST_FNID(0x24u, 0x03u)

#define QCOM_SCM_MP_ASSIGN_ARGINFO      0x1117ULL

#define QCOM_SCM_INTERRUPTED            1
#define QCOM_SCM_WAITQ_SLEEP            2
#define QCOM_SCM_WAITQ_WAKE             3
#define QCOM_SCM_V2_EBUSY               (-12)

#define QCOM_SCM_VMID_HLOS              0x03u
#define QCOM_SCM_VMID_CDSP              0x1Eu
#define QCOM_SCM_PERM_RW                0x06u

#pragma pack(push, 1)
typedef struct {
    UCHAR  Ident[16];
    USHORT Type;
    USHORT Machine;
    ULONG  Version;
    ULONG  Entry;
    ULONG  PhOff;
    ULONG  ShOff;
    ULONG  Flags;
    USHORT EhSize;
    USHORT PhEntSize;
    USHORT PhNum;
    USHORT ShEntSize;
    USHORT ShNum;
    USHORT ShStrNdx;
} CDSP_ELF32_EHDR;

typedef struct {
    ULONG Type;
    ULONG Offset;
    ULONG VAddr;
    ULONG PAddr;
    ULONG FileSz;
    ULONG MemSz;
    ULONG Flags;
    ULONG Align;
} CDSP_ELF32_PHDR;

typedef struct {
    ULONGLONG MemAddr;
    ULONGLONG MemSize;
} QCOM_SCM_MEM_MAP_INFO;

typedef struct {
    ULONG Vmid;
    ULONG Perm;
    ULONGLONG Ctx;
    ULONG CtxSize;
    ULONG Reserved;
} QCOM_SCM_DST_VM_PERM;
#pragma pack(pop)

C_ASSERT(sizeof(QCOM_SCM_MEM_MAP_INFO) == 16);
C_ASSERT(sizeof(QCOM_SCM_DST_VM_PERM) == 24);

typedef struct {
    ULONG Wait, Control, Status, Enable, MsgId, CmdStride;
} RSC_LAYOUT;

static const RSC_LAYOUT kRscV2 = { 0x10, 0x14, 0x18, 0x1C, 0x30, 20 };
static const RSC_LAYOUT kRscV3 = { 0x20, 0x24, 0x28, 0x2C, 0x34, 24 };

typedef struct {
    ULONGLONG a0, a1, a2, a3, a6;
} QCOM_SMC_RES;

typedef struct {
    PUCHAR CmdDb;
    PUCHAR Rsc;
    PUCHAR Qmp;
    PUCHAR Ipcc;
} CDSP_HW_MAP;

static volatile LONG gCdspPasBusy = 0;
static volatile LONG gGlobalSyncShared = 0;
static ULONGLONG gWokenWqMask = 0;

static __forceinline ULONG MmioRd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}
static __forceinline USHORT MmioRd16(PUCHAR base, ULONG off) {
    return READ_REGISTER_USHORT((volatile USHORT *)(base + off));
}
static __forceinline VOID MmioWr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID PasSleepMs(ULONG ms) {
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static VOID AppendHex(CHAR *buf, ULONG cap, ULONG *pos, ULONGLONG v, ULONG digits) {
    static const CHAR hex[] = "0123456789abcdef";
    if (*pos + 2 + digits >= cap) return;
    buf[(*pos)++] = '0';
    buf[(*pos)++] = 'x';
    for (ULONG i = 0; i < digits; i++) {
        buf[(*pos)++] = hex[(v >> ((digits - 1u - i) * 4u)) & 0xFu];
    }
}

static VOID AppendStr(CHAR *buf, ULONG cap, ULONG *pos, const CHAR *s) {
    while (*s && *pos + 1 < cap) buf[(*pos)++] = *s++;
}

static VOID TraceStep(const CHAR *tag, ULONG step, ULONGLONG arg0, ULONGLONG arg1, LONG status) {
    CHAR line[192];
    ULONG pos = 0;
    AppendStr(line, sizeof(line), &pos, "step=");
    AppendHex(line, sizeof(line), &pos, step, 2);
    AppendStr(line, sizeof(line), &pos, " ");
    AppendStr(line, sizeof(line), &pos, tag);
    AppendStr(line, sizeof(line), &pos, " a0=");
    AppendHex(line, sizeof(line), &pos, arg0, 8);
    AppendStr(line, sizeof(line), &pos, " a1=");
    AppendHex(line, sizeof(line), &pos, arg1, 16);
    AppendStr(line, sizeof(line), &pos, " st=");
    AppendHex(line, sizeof(line), &pos, (ULONG)status, 8);
    AppendStr(line, sizeof(line), &pos, "\r\n");

    DECLARE_CONST_UNICODE_STRING(path, L"\\??\\C:\\ProgramData\\Dada\\Npu\\cdsp-boot-trace.txt");
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, (PUNICODE_STRING)&path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(&h, FILE_APPEND_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN_IF,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH, NULL, 0);
    if (NT_SUCCESS(st)) {
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, line, pos, NULL, NULL);
        ZwClose(h);
    }
}

static __declspec(noinline) VOID SmcccSmcQuirk(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG quirk_a6,
    QCOM_SMC_RES *out)
{
    register ULONGLONG x0 __asm__("x0") = fn_id;
    register ULONGLONG x1 __asm__("x1") = arginfo;
    register ULONGLONG x2 __asm__("x2") = arg0;
    register ULONGLONG x3 __asm__("x3") = arg1;
    register ULONGLONG x4 __asm__("x4") = arg2;
    register ULONGLONG x5 __asm__("x5") = arg3;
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

static VOID SmcDoQuirkLoop(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    QCOM_SMC_RES *res,
    QCOM_NPU_U32 *interrupted_count)
{
    ULONGLONG cur_fn = fn_id;
    ULONGLONG a6 = 0;
    for (ULONG iter = 0; iter < 500000u; iter++) {
        SmcccSmcQuirk(cur_fn, arginfo, arg0, arg1, arg2, arg3, a6, res);
        if ((LONG)res->a0 != QCOM_SCM_INTERRUPTED) return;
        cur_fn = res->a0;
        a6 = res->a6;
        if (interrupted_count) (*interrupted_count)++;
    }
}

static BOOLEAN PollWaitqReady(ULONG target_wq, QCOM_NPU_U32 *interrupted_count) {
    const ULONGLONG bit = 1ULL << (target_wq & 63u);
    for (ULONG poll = 0; poll < 3000u; poll++) {
        if (gWokenWqMask & bit) {
            gWokenWqMask &= ~bit;
            return TRUE;
        }
        for (ULONG drain = 0; drain < 16u; drain++) {
            QCOM_SMC_RES wq_res;
            RtlZeroMemory(&wq_res, sizeof(wq_res));
            SmcDoQuirkLoop(QCOM_SCM_FN_WAITQ_GET_WQ_CTX, 0, 0, 0, 0, 0, &wq_res, interrupted_count);
            if ((LONG)wq_res.a0 != 0) break;
            ULONG woken_wq = (ULONG)wq_res.a1;
            ULONG more = (ULONG)wq_res.a3;
            gWokenWqMask |= (1ULL << (woken_wq & 63u));
            if (!more) break;
        }
        if (gWokenWqMask & bit) {
            gWokenWqMask &= ~bit;
            return TRUE;
        }
        PasSleepMs(1);
    }
    return FALSE;
}

static NTSTATUS QcomScmCall4(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    DADA_CDSP_BOOT_RESULT *reply)
{
    PLATFORM_LOCK_GUARD pil_guard;
    RtlZeroMemory(&pil_guard, sizeof(pil_guard));
    NTSTATUS lock_st = PlatformPilLockAcquire(&pil_guard);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    NTSTATUS final_st = STATUS_DEVICE_BUSY;
    for (ULONG busy_try = 0; busy_try <= 20u; busy_try++) {
        ULONGLONG cur_fn = fn_id;
        ULONGLONG cur_info = arginfo;
        ULONGLONG c0 = arg0, c1 = arg1, c2 = arg2, c3 = arg3;
        QCOM_SMC_RES res;
        RtlZeroMemory(&res, sizeof(res));

        for (ULONG wq_try = 0; wq_try < 500u; wq_try++) {
            SmcDoQuirkLoop(cur_fn, cur_info, c0, c1, c2, c3, &res,
                           reply ? &reply->InterruptedRetries : NULL);
            if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP && (LONG)res.a0 != QCOM_SCM_WAITQ_WAKE) break;

            BOOLEAN is_wake = ((LONG)res.a0 == QCOM_SCM_WAITQ_WAKE);
            ULONG wq_ctx = (ULONG)res.a1;
            ULONG smc_call_ctx = (ULONG)res.a2;
            if (!is_wake) {
                if (reply) reply->WaitqSleeps++;
                if (!PollWaitqReady(wq_ctx, reply ? &reply->InterruptedRetries : NULL)) {
                    PasSleepMs(2);
                }
            }
            cur_fn = is_wake ? QCOM_SCM_FN_WAITQ_ACK : QCOM_SCM_FN_WAITQ_RESUME;
            cur_info = 1ULL;
            c0 = smc_call_ctx;
            c1 = 0;
            c2 = 0;
            c3 = 0;
        }

        if (reply) {
            reply->ScmRet = (int)(LONG)res.a0;
            reply->ScmRes0 = res.a1;
            reply->ScmRes1 = res.a2;
        }

        if ((LONG)res.a0 == QCOM_SCM_V2_EBUSY) {
            PasSleepMs(30);
            continue;
        }
        final_st = ((LONG)res.a0 != 0) ? STATUS_UNSUCCESSFUL : STATUS_SUCCESS;
        PlatformLockRelease(&pil_guard);
        return final_st;
    }
    PlatformLockRelease(&pil_guard);
    return final_st;
}

static NTSTATUS QcomScmAssignGlobalSync(DADA_CDSP_BOOT_RESULT *reply) {
    if (InterlockedCompareExchange(&gGlobalSyncShared, 0, 0) != 0) {
        reply->GlobalSyncStatus = (QCOM_NPU_U32)STATUS_SUCCESS;
        return STATUS_SUCCESS;
    }

    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR page = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, low, high, boundary, MmNonCached);
    if (!page) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(page, PAGE_SIZE);

    ULONGLONG page_phys = (ULONGLONG)MmGetPhysicalAddress(page).QuadPart;
    const ULONG src_vm[1] = { QCOM_SCM_VMID_HLOS };
    QCOM_SCM_DST_VM_PERM dst[2];
    RtlZeroMemory(dst, sizeof(dst));
    dst[0].Vmid = QCOM_SCM_VMID_HLOS; dst[0].Perm = QCOM_SCM_PERM_RW;
    dst[1].Vmid = QCOM_SCM_VMID_CDSP; dst[1].Perm = QCOM_SCM_PERM_RW;

    ULONG off_src = 0x000u;
    ULONG off_map = 0x040u;
    ULONG off_dst = 0x080u;
    ULONG off_ext = 0x100u;

    RtlCopyMemory(page + off_src, src_vm, sizeof(src_vm));
    QCOM_SCM_MEM_MAP_INFO *map_info = (QCOM_SCM_MEM_MAP_INFO *)(page + off_map);
    map_info->MemAddr = CDSP_GLOBAL_SYNC_PHYS;
    map_info->MemSize = CDSP_GLOBAL_SYNC_SIZE;
    RtlCopyMemory(page + off_dst, dst, sizeof(dst));

    ULONGLONG *ext = (ULONGLONG *)(page + off_ext);
    ext[0] = sizeof(src_vm);
    ext[1] = page_phys + off_dst;
    ext[2] = sizeof(dst);
    ext[3] = 0ULL;
    KeMemoryBarrier();

    DADA_CDSP_BOOT_RESULT tmp;
    RtlZeroMemory(&tmp, sizeof(tmp));
    NTSTATUS st = QcomScmCall4(
        QCOM_SCM_FN_MP_ASSIGN,
        QCOM_SCM_MP_ASSIGN_ARGINFO,
        page_phys + off_map,
        sizeof(QCOM_SCM_MEM_MAP_INFO),
        page_phys + off_src,
        page_phys + off_ext,
        &tmp);
    if (NT_SUCCESS(st) && tmp.ScmRes0 != 0) {
        st = STATUS_UNSUCCESSFUL;
    }

    reply->InterruptedRetries += tmp.InterruptedRetries;
    reply->WaitqSleeps += tmp.WaitqSleeps;
    reply->GlobalSyncStatus = (QCOM_NPU_U32)st;
    reply->GlobalSyncScmRet = tmp.ScmRet;
    reply->GlobalSyncScmRes0 = tmp.ScmRes0;
    if (NT_SUCCESS(st)) {
        InterlockedExchange(&gGlobalSyncShared, 1);
    }

    MmFreeContiguousMemorySpecifyCache(page, PAGE_SIZE, MmNonCached);
    return st;
}

static ULONG CmdDbFindEntry(PUCHAR db, const CHAR *name, ULONG *out_hdr) {
    if (MmioRd32(db, 4) != CMD_DB_MAGIC) return 0;
    ULONG id[2] = { 0, 0 };
    for (ULONG i = 0; i < 8 && name[i]; i++) {
        id[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i % 4u));
    }
    for (ULONG s = 0; s < 8; s++) {
        ULONG slv = 8u + s * 16u;
        if (MmioRd16(db, slv) == 0) break;
        ULONG entry = 144u + MmioRd16(db, slv + 2u);
        ULONG count = MmioRd16(db, slv + 6u);
        for (; count > 0 && entry + 24u <= CMD_DB_SIZE; count--, entry += 24u) {
            if (MmioRd32(db, entry) == id[0] && MmioRd32(db, entry + 4u) == id[1]) {
                if (out_hdr) *out_hdr = slv;
                return entry;
            }
        }
    }
    return 0;
}

static ULONG CmdDbAddr(PUCHAR db, const CHAR *name) {
    ULONG e = CmdDbFindEntry(db, name, NULL);
    return e ? MmioRd32(db, e + 16u) : 0;
}

static USHORT CmdDbAuxLen(PUCHAR db, const CHAR *name) {
    ULONG e = CmdDbFindEntry(db, name, NULL);
    return e ? MmioRd16(db, e + 20u) : 0;
}

static USHORT CmdDbAuxWord(PUCHAR db, const CHAR *name, ULONG idx) {
    ULONG hdr = 0;
    ULONG e = CmdDbFindEntry(db, name, &hdr);
    if (!e || (idx + 1u) * 2u > MmioRd16(db, e + 20u)) return 0;
    ULONG off = 144u + MmioRd16(db, hdr + 4u) + MmioRd16(db, e + 22u) + idx * 2u;
    return (off + 2u <= CMD_DB_SIZE) ? MmioRd16(db, off) : 0;
}

static BOOLEAN RscWriteSync(PUCHAR rsc, ULONG off, ULONG val) {
    MmioWr32(rsc, off, val);
    for (ULONG i = 0; i < 1000u; i++) {
        if (MmioRd32(rsc, off) == val) return TRUE;
        KeStallExecutionProcessor(1);
    }
    return FALSE;
}

static NTSTATUS RpmhXferSingle(CDSP_HW_MAP *hw, ULONG address, ULONG *value, BOOLEAN write) {
    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS lock_st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    const RSC_LAYOUT *layout = (((MmioRd32(hw->Rsc, 0) >> 16) & 0xFFu) >= 3u) ? &kRscV3 : &kRscV2;
    ULONG chosen = RSC_ACTIVE_TCS;
    ULONG base = 0;
    for (ULONG pass = 0; pass < 2u && chosen == RSC_ACTIVE_TCS; pass++) {
        for (ULONG tcs = 0; tcs < RSC_ACTIVE_TCS; tcs++) {
            ULONG b = RSC_TCS_OFF + tcs * RSC_TCS_STRIDE;
            ULONG st = MmioRd32(hw->Rsc, b + layout->Status);
            if (st != 0 && st != MAXULONG &&
                (pass == 1u ||
                 (MmioRd32(hw->Rsc, b + layout->Control) == 0 &&
                  MmioRd32(hw->Rsc, b + layout->Enable) == 0 &&
                  MmioRd32(hw->Rsc, b + layout->Wait) == 0 &&
                  (MmioRd32(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_STATUS) & (1u << tcs)) == 0))) {
                chosen = tcs;
                base = b;
                break;
            }
        }
    }
    if (chosen == RSC_ACTIVE_TCS) {
        PlatformLockRelease(&guard);
        return STATUS_DEVICE_BUSY;
    }

    ULONG irq_en = MmioRd32(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_ENABLE);
    BOOLEAN ok = RscWriteSync(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_ENABLE, irq_en & ~(1u << chosen));
    MmioWr32(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_CLEAR, 1u << chosen);
    MmioWr32(hw->Rsc, base + layout->Control, MmioRd32(hw->Rsc, base + layout->Control) & ~RSC_AMC_TRIGGER);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->Control, 0);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->Enable, 0);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->MsgId, write ? RSC_MSGID_WRITE_ACK : RSC_MSGID_READ_ACK);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->MsgId + 4u, address);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->MsgId + 8u, write ? *value : 0u);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->Wait, 1u);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->Enable, 1u);
    ok = ok && RscWriteSync(hw->Rsc, base + layout->Control, RSC_AMC_ENABLE);

    BOOLEAN done = FALSE;
    if (ok) {
        MmioWr32(hw->Rsc, base + layout->Control, RSC_AMC_ENABLE | RSC_AMC_TRIGGER);
        for (ULONG retry = 0; retry < 200u && !done; retry++) {
            KeStallExecutionProcessor(100);
            done = (MmioRd32(hw->Rsc, base + layout->Status) != 0) &&
                   ((MmioRd32(hw->Rsc, base + layout->MsgId + 12u) & RSC_CMD_DONE) == RSC_CMD_DONE);
        }
        if (done && !write && value) {
            *value = MmioRd32(hw->Rsc, base + layout->MsgId + 16u);
        }
    }

    RscWriteSync(hw->Rsc, base + layout->Control, RSC_AMC_ENABLE);
    RscWriteSync(hw->Rsc, base + layout->Control, 0);
    RscWriteSync(hw->Rsc, base + layout->Enable, 0);
    RscWriteSync(hw->Rsc, base + layout->Wait, 0);
    MmioWr32(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_CLEAR, 1u << chosen);
    RscWriteSync(hw->Rsc, RSC_TCS_OFF + RSC_IRQ_ENABLE, irq_en);

    PlatformLockRelease(&guard);
    return (ok && done) ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
}

static NTSTATUS RpmhWriteSingle(CDSP_HW_MAP *hw, ULONG address, ULONG value) {
    return RpmhXferSingle(hw, address, &value, TRUE);
}

static NTSTATUS RpmhReadSingle(CDSP_HW_MAP *hw, ULONG address, ULONG *value_out) {
    ULONG v = 0;
    NTSTATUS st = RpmhXferSingle(hw, address, &v, FALSE);
    if (NT_SUCCESS(st) && value_out) *value_out = v;
    return st;
}

static NTSTATUS VoteArcMinLevel(CDSP_HW_MAP *hw, const CHAR *name, USHORT min_level) {
    ULONG addr = CmdDbAddr(hw->CmdDb, name);
    ULONG count = min((ULONG)(CmdDbAuxLen(hw->CmdDb, name) / 2u), 16u);
    for (ULONG lvl = 1; lvl < count; lvl++) {
        if (CmdDbAuxWord(hw->CmdDb, name, lvl) == 0) {
            count = lvl;
            break;
        }
    }
    if (!addr || !count) return STATUS_NOT_FOUND;
    ULONG selector = count - 1u;
    if (min_level > 0) {
        for (ULONG lvl = 0; lvl < count; lvl++) {
            if (CmdDbAuxWord(hw->CmdDb, name, lvl) >= min_level) {
                selector = lvl;
                break;
            }
        }
    }
    return RpmhWriteSingle(hw, addr, selector);
}

static BOOLEAN QmpWait32(PUCHAR qmp, ULONG off, ULONG val) {
    for (ULONG i = 0; i < 1000u; i++) {
        if (MmioRd32(qmp, off) == val) return TRUE;
        PasSleepMs(1);
    }
    return FALSE;
}

static NTSTATUS QmpSendCdspLoadState(CDSP_HW_MAP *hw, BOOLEAN on) {
    PLATFORM_LOCK_GUARD guard;
    RtlZeroMemory(&guard, sizeof(guard));
    NTSTATUS lock_st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    NTSTATUS st = STATUS_SUCCESS;
    if (MmioRd32(hw->Qmp, 0) != QMP_MAGIC || MmioRd32(hw->Qmp, 4u) != 1u) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto out;
    }
    if (MmioRd32(hw->Qmp, 0x34u) < sizeof(ULONG) + QMP_MSG_LEN ||
        MmioRd32(hw->Qmp, 0x38u) > QMP_SIZE - sizeof(ULONG) - QMP_MSG_LEN) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto out;
    }
    if (!(MmioRd32(hw->Qmp, 0x24u) == QMP_STATE_UP &&
          MmioRd32(hw->Qmp, 0x28u) == QMP_STATE_UP &&
          MmioRd32(hw->Qmp, 0x2Cu) == QMP_STATE_UP &&
          MmioRd32(hw->Qmp, 0x14u) == QMP_STATE_UP &&
          MmioRd32(hw->Qmp, 0x18u) == QMP_STATE_UP &&
          MmioRd32(hw->Qmp, 0x30u) == QMP_STATE_UP)) {
        MmioWr32(hw->Qmp, 0x10u, MmioRd32(hw->Qmp, 0x0Cu));
        MmioWr32(hw->Qmp, 0x24u, QMP_STATE_UP);
        MmioWr32(hw->Ipcc, IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x28u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
        MmioWr32(hw->Qmp, 0x2Cu, QMP_STATE_UP);
        MmioWr32(hw->Ipcc, IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x14u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
        MmioWr32(hw->Qmp, 0x18u, QMP_STATE_UP);
        MmioWr32(hw->Ipcc, IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x30u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
    }

    const CHAR *msg = on
        ? "{class: image, res: load_state, name: cdsp, val: on}"
        : "{class: image, res: load_state, name: cdsp, val: off}";
    ULONG msg_len = 0;
    while (msg[msg_len] && msg_len < QMP_MSG_LEN) msg_len++;

    ULONG words[QMP_MSG_LEN / sizeof(ULONG)];
    RtlZeroMemory(words, sizeof(words));
    RtlCopyMemory(words, msg, msg_len);
    ULONG mbox = MmioRd32(hw->Qmp, 0x38u);
    for (ULONG w = 0; w < RTL_NUMBER_OF(words); w++) {
        MmioWr32(hw->Qmp, mbox + sizeof(ULONG) * (w + 1u), words[w]);
    }
    MmioWr32(hw->Qmp, mbox, QMP_MSG_LEN);
    (VOID)MmioRd32(hw->Qmp, mbox);
    MmioWr32(hw->Ipcc, IPCC_SEND_ID, 0);
    if (!QmpWait32(hw->Qmp, mbox, 0)) {
        MmioWr32(hw->Qmp, mbox, 0);
        st = STATUS_IO_TIMEOUT;
        goto out;
    }

out:
    PlatformLockRelease(&guard);
    return st;
}

static NTSTATUS OpenRelativeFile(HANDLE rootDir, PCWSTR relPath, HANDLE *outHandle, ULONGLONG *outSize) {
    UNICODE_STRING us;
    RtlInitUnicodeString(&us, relPath);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &us, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, rootDir, NULL);
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    HANDLE h = NULL;
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | FILE_READ_ATTRIBUTES | SYNCHRONIZE,
                               &oa, &iosb, NULL, 0, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st)) {
        ZwClose(h);
        return st;
    }
    *outHandle = h;
    *outSize = (ULONGLONG)fsi.EndOfFile.QuadPart;
    return STATUS_SUCCESS;
}

static NTSTATUS StreamSegmentRelative(HANDLE rootDir, PCWSTR stem, ULONG index, PUCHAR dst, ULONG expectedSize) {
    WCHAR path[48];
    ULONG pos = 0;
    const WCHAR *prefix = L"CDSP\\";
    for (ULONG i = 0; prefix[i] && pos + 8 < RTL_NUMBER_OF(path); i++) path[pos++] = prefix[i];
    for (ULONG i = 0; stem[i] && pos + 6 < RTL_NUMBER_OF(path); i++) path[pos++] = stem[i];
    path[pos++] = L'.';
    path[pos++] = L'b';
    path[pos++] = (WCHAR)(L'0' + ((index / 10u) % 10u));
    path[pos++] = (WCHAR)(L'0' + (index % 10u));
    path[pos] = 0;

    HANDLE h = NULL;
    ULONGLONG fsize = 0;
    NTSTATUS st = OpenRelativeFile(rootDir, path, &h, &fsize);
    if (!NT_SUCCESS(st)) return st;
    if (fsize != expectedSize) {
        ZwClose(h);
        return STATUS_DATA_ERROR;
    }

    const ULONG chunkCap = 0x40000u;
    PUCHAR scratch = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, min(expectedSize, chunkCap), CDSP_PAS_TAG);
    if (!scratch) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONG done = 0;
    while (done < expectedSize) {
        ULONG ask = min(expectedSize - done, chunkCap);
        IO_STATUS_BLOCK iosb;
        RtlZeroMemory(&iosb, sizeof(iosb));
        st = ZwReadFile(h, NULL, NULL, NULL, &iosb, scratch, ask, NULL, NULL);
        if (!NT_SUCCESS(st) || iosb.Information != ask) {
            st = NT_SUCCESS(st) ? STATUS_DATA_ERROR : st;
            break;
        }
        RtlCopyMemory(dst + done, scratch, ask);
        done += ask;
    }

    ExFreePoolWithTag(scratch, CDSP_PAS_TAG);
    ZwClose(h);
    return st;
}

static NTSTATUS PilLoadAndAuthCdsp(
    HANDLE driverDir,
    PCWSTR stem,
    ULONG pasId,
    ULONGLONG memPhys,
    ULONG memSize,
    ULONG baseStep,
    PUCHAR *retainedMeta,
    ULONG *retainedMetaSize,
    DADA_CDSP_BOOT_RESULT *reply)
{
    *retainedMeta = NULL;
    *retainedMetaSize = 0;

    WCHAR mdtPath[48];
    ULONG pos = 0;
    const WCHAR *prefix = L"CDSP\\";
    for (ULONG i = 0; prefix[i] && pos + 8 < RTL_NUMBER_OF(mdtPath); i++) mdtPath[pos++] = prefix[i];
    for (ULONG i = 0; stem[i] && pos + 6 < RTL_NUMBER_OF(mdtPath); i++) mdtPath[pos++] = stem[i];
    mdtPath[pos++] = L'.'; mdtPath[pos++] = L'm'; mdtPath[pos++] = L'd'; mdtPath[pos++] = L't';
    mdtPath[pos] = 0;

    reply->Step = baseStep;
    HANDLE hMdt = NULL;
    ULONGLONG mdtFsize = 0;
    NTSTATUS st = OpenRelativeFile(driverDir, mdtPath, &hMdt, &mdtFsize);
    if (!NT_SUCCESS(st)) return st;
    if (mdtFsize < sizeof(CDSP_ELF32_EHDR) || mdtFsize > 0x40000u) {
        ZwClose(hMdt);
        return STATUS_DATA_ERROR;
    }

    ULONG mdtSize = (ULONG)mdtFsize;
    PUCHAR mdt = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, mdtSize, CDSP_PAS_TAG);
    if (!mdt) {
        ZwClose(hMdt);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    st = ZwReadFile(hMdt, NULL, NULL, NULL, &iosb, mdt, mdtSize, NULL, NULL);
    ZwClose(hMdt);
    if (!NT_SUCCESS(st) || iosb.Information != mdtSize) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return NT_SUCCESS(st) ? STATUS_DATA_ERROR : st;
    }

    const CDSP_ELF32_EHDR *ehdr = (const CDSP_ELF32_EHDR *)mdt;
    if (*(const ULONG *)ehdr->Ident != 0x464C457Fu || ehdr->Ident[4] != 1u || ehdr->Ident[5] != 1u ||
        (ehdr->PhOff & 3u) != 0 || ehdr->PhEntSize != sizeof(CDSP_ELF32_PHDR) || ehdr->PhNum < 2u ||
        (ULONGLONG)ehdr->PhOff + (ULONGLONG)ehdr->PhNum * sizeof(CDSP_ELF32_PHDR) > mdtSize) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return STATUS_DATA_ERROR;
    }

    const CDSP_ELF32_PHDR *phdrs = (const CDSP_ELF32_PHDR *)(mdt + ehdr->PhOff);
    ULONG hashIdx = 0;
    for (ULONG i = 1; i < ehdr->PhNum; i++) {
        if ((phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH) {
            hashIdx = i;
            break;
        }
    }
    if (phdrs[0].Type == ELF_PT_LOAD || hashIdx == 0 ||
        phdrs[0].FileSz < ehdr->PhOff + (ULONG)ehdr->PhNum * sizeof(CDSP_ELF32_PHDR)) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return STATUS_DATA_ERROR;
    }

    ULONG ehdrSize = phdrs[0].FileSz;
    ULONG hashSize = phdrs[hashIdx].FileSz;
    ULONG metaSize = ehdrSize + hashSize;
    if (ehdrSize > mdtSize || metaSize == 0 || metaSize > 0x40000u) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return STATUS_DATA_ERROR;
    }

    ULONGLONG minAddr = MAXULONGLONG, maxAddr = 0;
    BOOLEAN relocate = FALSE;
    for (ULONG i = 0; i < ehdr->PhNum; i++) {
        if (phdrs[i].Type != ELF_PT_LOAD || (phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH || phdrs[i].MemSz == 0) {
            continue;
        }
        if (phdrs[i].FileSz > phdrs[i].MemSz || (phdrs[i].PAddr & 3u) != 0) {
            ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
            return STATUS_DATA_ERROR;
        }
        if (phdrs[i].Flags & MDT_RELOCATABLE) relocate = TRUE;
        if (phdrs[i].PAddr < minAddr) minAddr = phdrs[i].PAddr;
        ULONGLONG segEnd = ((ULONGLONG)phdrs[i].PAddr + phdrs[i].MemSz + 0xFFFu) & ~0xFFFULL;
        if (segEnd > maxAddr) maxAddr = segEnd;
    }
    ULONGLONG reloc = relocate ? minAddr : memPhys;
    if (maxAddr <= minAddr || (maxAddr - reloc) > memSize) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return STATUS_BUFFER_OVERFLOW;
    }

    ULONG metaAlloc = (metaSize + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR metaBuf = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(metaAlloc, low, high, boundary, MmNonCached);
    if (!metaBuf) {
        ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(metaBuf, metaAlloc);
    RtlCopyMemory(metaBuf, mdt, ehdrSize);
    if (metaSize == mdtSize) {
        RtlCopyMemory(metaBuf + ehdrSize, mdt + ehdrSize, hashSize);
    } else if ((ULONGLONG)phdrs[hashIdx].Offset + hashSize <= mdtSize) {
        RtlCopyMemory(metaBuf + ehdrSize, mdt + phdrs[hashIdx].Offset, hashSize);
    } else {
        st = StreamSegmentRelative(driverDir, stem, hashIdx, metaBuf + ehdrSize, hashSize);
        if (!NT_SUCCESS(st)) goto out;
    }
    KeMemoryBarrier();
    PHYSICAL_ADDRESS metaPhys = MmGetPhysicalAddress(metaBuf);

    /* 1. PAS_INIT_IMAGE (0x42000201) */
    reply->Step = baseStep + 1u;
    TraceStep("before_PAS_INIT", reply->Step, pasId, (ULONGLONG)metaPhys.QuadPart, 0);
    st = QcomScmCall4(QCOM_SCM_FN_PAS_INIT_IMAGE, 0x82ULL, pasId, (ULONGLONG)metaPhys.QuadPart, 0, 0, reply);
    TraceStep("after_PAS_INIT", reply->Step, pasId, reply->ScmRes0, reply->ScmRet);
    if (!NT_SUCCESS(st)) goto out;

    /* 2. PAS_MEM_SETUP (0x42000202) */
    if (relocate) {
        reply->Step = baseStep + 2u;
        TraceStep("before_PAS_MEM_SETUP", reply->Step, pasId, memPhys, 0);
        st = QcomScmCall4(QCOM_SCM_FN_PAS_MEM_SETUP, 0x03ULL, pasId, memPhys, maxAddr - minAddr, 0, reply);
        TraceStep("after_PAS_MEM_SETUP", reply->Step, pasId, maxAddr - minAddr, reply->ScmRet);
        if (!NT_SUCCESS(st)) goto out;
    }

    /* 3. Load split segments into WC mapping and unmap BEFORE PAS_AUTH_AND_RESET */
    reply->Step = baseStep + 3u;
    PHYSICAL_ADDRESS segPa = { .QuadPart = (LONGLONG)memPhys };
    PUCHAR mapped = (PUCHAR)MmMapIoSpaceEx(segPa, memSize, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!mapped) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto out;
    }
    for (ULONG i = 0; i < ehdr->PhNum; i++) {
        if (phdrs[i].Type != ELF_PT_LOAD || (phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH || phdrs[i].MemSz == 0) {
            continue;
        }
        ULONG off = (ULONG)(phdrs[i].PAddr - reloc);
        if (phdrs[i].FileSz > 0) {
            st = StreamSegmentRelative(driverDir, stem, i, mapped + off, phdrs[i].FileSz);
            if (!NT_SUCCESS(st)) break;
        }
        if (phdrs[i].MemSz > phdrs[i].FileSz) {
            RtlZeroMemory(mapped + off + phdrs[i].FileSz, phdrs[i].MemSz - phdrs[i].FileSz);
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(mapped, memSize);
    TraceStep("after_segments", reply->Step, pasId, memPhys, (LONG)st);
    if (!NT_SUCCESS(st)) goto out;

    /* 4. PAS_AUTH_AND_RESET (0x42000205) */
    reply->Step = baseStep + 4u;
    TraceStep("before_PAS_AUTH_RESET", reply->Step, pasId, 0, 0);
    st = QcomScmCall4(QCOM_SCM_FN_PAS_AUTH_AND_RESET, 0x01ULL, pasId, 0, 0, 0, reply);
    TraceStep("after_PAS_AUTH_RESET", reply->Step, pasId, reply->ScmRes0, reply->ScmRet);

out:
    if (NT_SUCCESS(st)) {
        *retainedMeta = metaBuf;
        *retainedMetaSize = metaAlloc;
    } else {
        MmFreeContiguousMemorySpecifyCache(metaBuf, metaAlloc, MmNonCached);
    }
    ExFreePoolWithTag(mdt, CDSP_PAS_TAG);
    return st;
}

static ULONG ComputeLinkFlags(NPU *n) {
    return (n->Firmware ? QCOM_NPU_FIRMWARE : 0u) |
           ((n->State & 2u) && !(n->State & 1u) ? QCOM_NPU_DSP_READY : 0u) |
           (n->Online && n->Acked && n->Rcid && !n->Closed ? QCOM_NPU_LINK_READY : 0u) |
           (n->MappingReady ? QCOM_NPU_DMA_READY : 0u) |
           (n->PagedMemory ? QCOM_NPU_PAGED_MEMORY : 0u);
}

static VOID UpdatePeerRegistry(WDFDEVICE device, NPU *n) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDeviceOpenRegistryKey(device, PLUGPLAY_REGKEY_DEVICE, KEY_SET_VALUE,
                                            WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(statusName, L"CdspPeerStatus");
        DECLARE_CONST_UNICODE_STRING(stateName, L"CdspPeerState");
        WdfRegistryAssignULong(key, &statusName, (ULONG)n->LastStatus);
        WdfRegistryAssignULong(key, &stateName, n->State);
        WdfRegistryClose(key);
    }
}

NTSTATUS DadaBootCdsp(WDFDEVICE device, NPU *n, DADA_CDSP_BOOT_RESULT *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Abi = QCOM_NPU_ABI;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->Step = 1u;
        reply->NtStatus = (QCOM_NPU_U32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }

    if (InterlockedCompareExchange(&gCdspPasBusy, 1, 0) != 0) {
        reply->Step = 2u;
        reply->NtStatus = (QCOM_NPU_U32)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    /* Fast path: if CDSP has already booted (item 94 present with valid header),
     * negotiate SMP2P + GLINK + SMMU directly without re-running PAS. */
    DADA_CDSP_PEER_SAMPLE peer;
    DadaSampleCdspPeer(n, &peer);
    if (peer.InboundBytes >= 20u && (peer.Version == 1u || peer.Version == 2u) && !(peer.State & 1u)) {
        reply->Step = 100u;
        n->State = peer.State;
        if (!n->Online || n->Closed) {
            n->VersionReady = n->Opening = n->Acked = n->Advertised = n->IntentRequested = FALSE;
            n->Rcid = n->IntentCount = n->PendingCommand = 0;
            n->In = n->Out = n->Desc = n->Tx = n->Rx = NULL;
            n->Partition = n->PartitionSize = 0;
            n->Closed = FALSE;
            n->Poisoned = FALSE;
            n->LastStatus = NpuLinkStart(n);
            TraceStep("fast_NpuLinkStart", 101u, peer.Version, peer.State, (LONG)n->LastStatus);
        } else {
            n->LastStatus = STATUS_SUCCESS;
        }
        if (NT_SUCCESS(n->LastStatus)) {
            for (ULONG i = 0; i < 250u; i++) {
                NpuLinkPoll(n);
                if ((n->State & 3u) == 2u && n->VersionReady && n->Acked && n->Rcid != 0) break;
                if (n->State & 1u) break;
                PasSleepMs(20);
            }
            TraceStep("fast_GLINK_poll", 102u,
                      (n->VersionReady ? 1u : 0u) | (n->Acked ? 2u : 0u) | (n->Rcid << 8),
                      n->State, (LONG)n->LastStatus);
            if (n->State & 1u) {
                DadaReadCdspCrashReason(n, reply->CrashReason, sizeof(reply->CrashReason));
                n->LastStatus = STATUS_DEVICE_HARDWARE_ERROR;
            } else {
                NTSTATUS mapSt = NpuMappingAcquire(n);
                reply->MappingStatus = (QCOM_NPU_U32)mapSt;
                reply->IommuBank = n->IommuBank;
                reply->PagedMemory = n->PagedMemory ? 1u : 0u;
                TraceStep("fast_SMMU_acquire", 103u, n->IommuBank, n->LastResult, (LONG)mapSt);
                if (NT_SUCCESS(n->LastStatus)) {
                    WdfTimerStart(n->Timer, WDF_REL_TIMEOUT_IN_MS(1));
                }
            }
        }
        UpdatePeerRegistry(device, n);
        reply->Smp2pState = n->State;
        reply->LinkFlags = ComputeLinkFlags(n);
        reply->NtStatus = (QCOM_NPU_U32)n->LastStatus;
        InterlockedExchange(&gCdspPasBusy, 0);
        return n->LastStatus;
    }

    typedef struct {
        const CHAR *Name;
        ULONG Addr;
        ULONG Orig;
        BOOLEAN Saved;
        BOOLEAN Voted;
        BOOLEAN DropToZero;
    } CDSP_PROXY_SLOT;
    CDSP_PROXY_SLOT arc_slots[4] = {
        { "xo.lvl",  0, 0, FALSE, FALSE, FALSE },
        { "cx.lvl",  0, 0, FALSE, FALSE, FALSE },
        { "mxc.lvl", 0, 0, FALSE, FALSE, FALSE },
        { "nsp.lvl", 0, 0, FALSE, FALSE, TRUE  }, /* Dedicated CDSP rail: always unvote to 0 */
    };
    CDSP_PROXY_SLOT bcm_slots[7];
    RtlZeroMemory(bcm_slots, sizeof(bcm_slots));
    HANDLE driverDir = NULL;
    PUCHAR dtbMeta = NULL, cdspMeta = NULL;
    ULONG dtbMetaSz = 0, cdspMetaSz = 0;
    CDSP_HW_MAP hw;
    RtlZeroMemory(&hw, sizeof(hw));

    PDRIVER_OBJECT driverObj = WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(device));
    reply->Step = 3u;
    /* Prefer external extracted firmware directory (\SystemRoot\System32\drivers\dada-cdsp),
     * falling back to DriverStore (%13%). */
    NTSTATUS st = STATUS_OBJECT_NAME_NOT_FOUND;
    {
        UNICODE_STRING extDirName;
        OBJECT_ATTRIBUTES extOa;
        IO_STATUS_BLOCK extIo;
        RtlInitUnicodeString(&extDirName, L"\\SystemRoot\\System32\\drivers\\dada-cdsp");
        InitializeObjectAttributes(&extOa, &extDirName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
        HANDLE extDir = NULL;
        if (NT_SUCCESS(ZwCreateFile(&extDir, FILE_LIST_DIRECTORY | SYNCHRONIZE, &extOa, &extIo, NULL, 0,
                                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, FILE_OPEN,
                                    FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
            UNICODE_STRING probeName;
            OBJECT_ATTRIBUTES probeOa;
            HANDLE probeFile = NULL;
            RtlInitUnicodeString(&probeName, L"CDSP\\cdsp.mdt");
            InitializeObjectAttributes(&probeOa, &probeName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, extDir, NULL);
            if (NT_SUCCESS(ZwCreateFile(&probeFile, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &probeOa, &extIo, NULL, 0,
                                        FILE_SHARE_READ, FILE_OPEN,
                                        FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                ZwClose(probeFile);
                driverDir = extDir;
                st = STATUS_SUCCESS;
            } else {
                ZwClose(extDir);
            }
        }
    }
    if (!NT_SUCCESS(st)) {
        WCHAR fwDirBuf[DADA_PKG_DIR_MAX_CHARS];
        if (DadaFwDirBuildPath(L"", fwDirBuf, RTL_NUMBER_OF(fwDirBuf))) {
            UNICODE_STRING fwDirName;
            OBJECT_ATTRIBUTES fwOa;
            IO_STATUS_BLOCK fwIo;
            RtlInitUnicodeString(&fwDirName, fwDirBuf);
            InitializeObjectAttributes(&fwOa, &fwDirName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
            HANDLE fwDir = NULL;
            if (NT_SUCCESS(ZwCreateFile(&fwDir, FILE_LIST_DIRECTORY | SYNCHRONIZE, &fwOa, &fwIo, NULL, 0,
                                        FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, FILE_OPEN,
                                        FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                UNICODE_STRING probeName;
                OBJECT_ATTRIBUTES probeOa;
                HANDLE probeFile = NULL;
                RtlInitUnicodeString(&probeName, L"CDSP\\cdsp.mdt");
                InitializeObjectAttributes(&probeOa, &probeName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, fwDir, NULL);
                if (NT_SUCCESS(ZwCreateFile(&probeFile, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &probeOa, &fwIo, NULL, 0,
                                            FILE_SHARE_READ, FILE_OPEN,
                                            FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                    ZwClose(probeFile);
                    driverDir = fwDir;
                    st = STATUS_SUCCESS;
                } else {
                    ZwClose(fwDir);
                }
            }
        }
    }
    if (!NT_SUCCESS(st)) {
        st = IoGetDriverDirectory(driverObj, DriverDirectoryImage, 0, &driverDir);
    }
    TraceStep("driver_dir", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 4u;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = CMD_DB_PHYS;
    hw.CmdDb = (PUCHAR)MmMapIoSpaceEx(pa, CMD_DB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = RSC_PHYS;
    hw.Rsc = (PUCHAR)MmMapIoSpaceEx(pa, RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = QMP_PHYS;
    hw.Qmp = (PUCHAR)MmMapIoSpaceEx(pa, QMP_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    hw.Ipcc = n->Ipcc;
    if (!hw.CmdDb || !hw.Rsc || !hw.Qmp || !hw.Ipcc) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }

    /* 1. Share Global_SYNC (0x82600000+0x100000) to {HLOS(3), CDSP(30)} RW (non-fatal if already shared) */
    reply->Step = 5u;
    TraceStep("before_GlobalSync", reply->Step, (ULONG)CDSP_GLOBAL_SYNC_PHYS, CDSP_GLOBAL_SYNC_SIZE, 0);
    NTSTATUS gsSt = QcomScmAssignGlobalSync(reply);
    TraceStep("after_GlobalSync", reply->Step, (ULONG)reply->GlobalSyncScmRet, reply->GlobalSyncScmRes0, (LONG)gsSt);

    /* 2. AOSS QMP load_state = cdsp on */
    reply->Step = 10u;
    TraceStep("before_QMP_cdsp_on", reply->Step, 0, 0, 0);
    st = QmpSendCdspLoadState(&hw, TRUE);
    TraceStep("after_QMP_cdsp_on", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 3. Vote XO + cx.lvl + mxc.lvl + nsp.lvl (level >= 384 -> selector 7 on Xiaomi 15).
     *    Save pre-boot APPS DRV votes for shared rails so cleanup releases proxy votes
     *    after CDSP handover (matching upstream qcom_q6v5_pas.c) without dropping below
     *    UEFI's baseline floor for active APPS peripherals. */
    for (ULONG i = 0; i < RTL_NUMBER_OF(arc_slots); i++) {
        arc_slots[i].Addr = CmdDbAddr(hw.CmdDb, arc_slots[i].Name);
        if (arc_slots[i].Addr && !arc_slots[i].DropToZero) {
            if (NT_SUCCESS(RpmhReadSingle(&hw, arc_slots[i].Addr, &arc_slots[i].Orig))) {
                arc_slots[i].Saved = TRUE;
            }
        }
    }
    TraceStep("before_ARC_orig", 10u,
              (arc_slots[0].Orig & 0xFFu) | ((arc_slots[1].Orig & 0xFFu) << 8) |
              ((arc_slots[2].Orig & 0xFFu) << 16) |
              ((arc_slots[0].Saved ? 1u : 0u) << 24) | ((arc_slots[1].Saved ? 1u : 0u) << 25) |
              ((arc_slots[2].Saved ? 1u : 0u) << 26),
              0, 0);

    reply->Step = 11u;
    st = VoteArcMinLevel(&hw, "xo.lvl", 0);
    if (NT_SUCCESS(st)) arc_slots[0].Voted = TRUE;
    TraceStep("after_xo", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 12u;
    st = VoteArcMinLevel(&hw, "cx.lvl", 384u);
    if (NT_SUCCESS(st)) arc_slots[1].Voted = TRUE;
    TraceStep("after_cx", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 13u;
    st = VoteArcMinLevel(&hw, "mxc.lvl", 384u);
    if (NT_SUCCESS(st)) arc_slots[2].Voted = TRUE;
    TraceStep("after_mxc", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 14u;
    st = VoteArcMinLevel(&hw, "nsp.lvl", 384u);
    if (NT_SUCCESS(st)) arc_slots[3].Voted = TRUE;
    TraceStep("after_nsp", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 4. Vote CDSP rproc_ddr + crypto_ddr BCMs */
    static const struct { const CHAR *Name; ULONG Val; BOOLEAN DropToZero; } kBcms[] = {
        { "CO0", 0x80u, TRUE  }, { "CE0", 0x80u, TRUE  }, { "SN3", 0x80u, TRUE  },
        { "SN0", 0x80u, FALSE }, { "SH1", 1u,    FALSE }, { "SH0", 1u,    FALSE },
        { "MC0", 0x80u, FALSE }
    };
    _Static_assert(RTL_NUMBER_OF(kBcms) == RTL_NUMBER_OF(bcm_slots), "bcm_slots size");
    reply->Step = 15u;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kBcms); i++) {
        ULONG addr = CmdDbAddr(hw.CmdDb, kBcms[i].Name);
        bcm_slots[i].Name = kBcms[i].Name;
        bcm_slots[i].Addr = addr;
        bcm_slots[i].DropToZero = kBcms[i].DropToZero;
        if (!addr) continue;
        if (!kBcms[i].DropToZero && NT_SUCCESS(RpmhReadSingle(&hw, addr, &bcm_slots[i].Orig))) {
            bcm_slots[i].Saved = TRUE;
        }
        st = RpmhWriteSingle(&hw, addr, BCM_TCS_CMD(kBcms[i].Val, kBcms[i].Val));
        if (NT_SUCCESS(st)) bcm_slots[i].Voted = TRUE;
        if (!NT_SUCCESS(st)) break;
    }
    TraceStep("after_BCMs", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 5. Load & authenticate cdsp_dtb (PAS 37 -> 0x9EB00000) */
    st = PilLoadAndAuthCdsp(driverDir, L"cdsp_dtb", CDSP_DTB_PAS_ID,
                            CDSP_DTB_MEM_PHYS, CDSP_DTB_MEM_SIZE,
                            20u, &dtbMeta, &dtbMetaSz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 6. Load & authenticate cdsp (PAS 18 -> 0x9D200000) */
    st = PilLoadAndAuthCdsp(driverDir, L"cdsp", CDSP_MAIN_PAS_ID,
                            CDSP_MAIN_MEM_PHYS, CDSP_MAIN_MEM_SIZE,
                            30u, &cdspMeta, &cdspMetaSz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 7. Start SMP2P outbound + GLINK immediately so CDSP can complete SMP2P version negotiation
     * and publish its slave-kernel ready/handover entry (SMEM item 94 waits for APSS item 432). */
    reply->Step = 40u;
    n->VersionReady = n->Opening = n->Acked = n->Advertised = n->IntentRequested = FALSE;
    n->Rcid = n->IntentCount = n->PendingCommand = 0;
    n->In = n->Out = n->Desc = n->Tx = n->Rx = NULL;
    n->Partition = n->PartitionSize = 0;
    n->Closed = FALSE;
    n->Poisoned = FALSE;
    st = NpuLinkStart(n);
    TraceStep("after_NpuLinkStart", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) {
        n->LastStatus = st;
        UpdatePeerRegistry(device, n);
        goto cleanup;
    }

    /* 8. Poll SMP2P + GLINK up to 5 seconds until slave-kernel ready AND fastrpcglink-apps-dsp open */
    reply->Step = 45u;
    for (ULONG w = 0; w < 250u; w++) {
        NpuLinkPoll(n);
        if ((n->State & 3u) == 2u && n->VersionReady && n->Acked && n->Rcid != 0) break;
        if (n->State & 1u) break;
        PasSleepMs(20);
    }
    TraceStep("after_GLINK_poll", reply->Step,
              (n->VersionReady ? 1u : 0u) | (n->Acked ? 2u : 0u) | (n->Rcid << 8),
              n->State, (LONG)n->LastStatus);

    if (n->State & 1u) {
        DadaReadCdspCrashReason(n, reply->CrashReason, sizeof(reply->CrashReason));
        st = STATUS_DEVICE_HARDWARE_ERROR;
        n->LastStatus = st;
        UpdatePeerRegistry(device, n);
        goto cleanup;
    }
    if ((n->State & 2u) == 0u) {
        st = STATUS_IO_TIMEOUT;
        n->LastStatus = st;
        UpdatePeerRegistry(device, n);
        goto cleanup;
    }

    /* 9. Acquire Apps SMMU + dedicated Stage-1 IOMMU context bank */
    reply->Step = 50u;
    NTSTATUS mapSt = NpuMappingAcquire(n);
    reply->MappingStatus = (QCOM_NPU_U32)mapSt;
    reply->IommuBank = n->IommuBank;
    reply->PagedMemory = n->PagedMemory ? 1u : 0u;
    TraceStep("after_SMMU_acquire", reply->Step, n->IommuBank, n->LastResult, (LONG)mapSt);

    if (NT_SUCCESS(st)) {
        WdfTimerStart(n->Timer, WDF_REL_TIMEOUT_IN_MS(1));
    }
    n->LastStatus = NT_SUCCESS(st) ? mapSt : st;
    UpdatePeerRegistry(device, n);
    reply->Smp2pState = n->State;
    reply->LinkFlags = ComputeLinkFlags(n);
    if (NT_SUCCESS(st)) reply->Step = 60u;

cleanup:
    /* Release CDSP boot-time RPMh proxy votes after handover (or on boot failure).
     * Drop nsp.lvl and boot-only BCMs (CO0/CE0/SN3) to 0; restore shared rails/BCMs
     * to their pre-boot APPS DRV floor so CDSP can sleep ~98% when idle. */
    if (hw.Rsc && hw.CmdDb) {
        ULONG unvoted_bcm = 0, unvoted_arc = 0;
        for (ULONG i = 0; i < RTL_NUMBER_OF(bcm_slots); i++) {
            if (!bcm_slots[i].Voted || !bcm_slots[i].Addr) continue;
            if (bcm_slots[i].DropToZero) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, BCM_TCS_UNVOTE))) unvoted_bcm++;
            } else if (bcm_slots[i].Saved) {
                ULONG restore = bcm_slots[i].Orig | BCM_TCS_UNVOTE;
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, restore))) unvoted_bcm++;
            }
        }
        /* Release ARC rails in reverse order (nsp -> mxc -> cx -> xo) */
        for (LONG i = (LONG)RTL_NUMBER_OF(arc_slots) - 1; i >= 0; i--) {
            if (!arc_slots[i].Voted || !arc_slots[i].Addr) continue;
            if (arc_slots[i].DropToZero) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, arc_slots[i].Addr, 0u))) unvoted_arc++;
            } else if (arc_slots[i].Saved) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, arc_slots[i].Addr, arc_slots[i].Orig))) unvoted_arc++;
            }
        }
        TraceStep("after_proxy_unvote", 61u, unvoted_arc, unvoted_bcm, 0);
    }
    if (cdspMeta) MmFreeContiguousMemorySpecifyCache(cdspMeta, cdspMetaSz, MmNonCached);
    if (dtbMeta) MmFreeContiguousMemorySpecifyCache(dtbMeta, dtbMetaSz, MmNonCached);
    if (hw.Qmp) MmUnmapIoSpace(hw.Qmp, QMP_MAP_SIZE);
    if (hw.Rsc) MmUnmapIoSpace(hw.Rsc, RSC_SIZE);
    if (hw.CmdDb) MmUnmapIoSpace(hw.CmdDb, CMD_DB_SIZE);
    if (driverDir) ZwClose(driverDir);
    reply->NtStatus = (QCOM_NPU_U32)st;
    InterlockedExchange(&gCdspPasBusy, 0);
    return st;
}

NTSTATUS DadaShutdownCdsp(WDFDEVICE device, NPU *n, DADA_CDSP_BOOT_RESULT *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Abi = QCOM_NPU_ABI;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->NtStatus = (QCOM_NPU_U32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }
    if (InterlockedCompareExchange(&gCdspPasBusy, 1, 0) != 0) {
        reply->NtStatus = (QCOM_NPU_U32)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    WdfTimerStop(n->Timer, TRUE);
    NpuLinkClose(n);
    NpuMappingRelease(n);

    reply->Step = 90u;
    NTSTATUS st = QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, CDSP_MAIN_PAS_ID, 0, 0, 0, reply);
    (VOID)QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, CDSP_DTB_PAS_ID, 0, 0, 0, NULL);

    PHYSICAL_ADDRESS pa = { .QuadPart = QMP_PHYS };
    PUCHAR qmp = (PUCHAR)MmMapIoSpaceEx(pa, QMP_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (qmp) {
        CDSP_HW_MAP hw = { NULL, NULL, qmp, n->Ipcc };
        (VOID)QmpSendCdspLoadState(&hw, FALSE);
        MmUnmapIoSpace(qmp, QMP_MAP_SIZE);
    }

    n->State = 0;
    n->LastStatus = STATUS_DEVICE_NOT_READY;
    UpdatePeerRegistry(device, n);
    reply->NtStatus = (QCOM_NPU_U32)st;
    InterlockedExchange(&gCdspPasBusy, 0);
    return st;
}

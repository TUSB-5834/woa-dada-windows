/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 PASSIVE_LEVEL ADSP PAS loader for Xiaomi 15 (dada, SM8750).
 *
 * Mirrors dada_linux drivers/firmware/qcom/qcom_scm-smc.c + drivers/remoteproc/qcom_q6v5_pas.c:
 *  - Runs at PASSIVE_LEVEL with CPU interrupts enabled (avoiding UEFI ScmDxeCompat's
 *    TPL_HIGH_LEVEL interrupt-masking deadlock on QCOM_SCM_INTERRUPTED=1).
 *  - Implements QCOM_SCM_QUIRK_A6, QCOM_SCM_WAITQ_SLEEP=2 (WAITQ_GET_WQ_CTX + WAITQ_RESUME),
 *    and QCOM_SCM_V2_EBUSY=-12 backoff.
 *  - Allocates 4KB-aligned physically contiguous MmNonCached metadata (<4GB) to avoid
 *    cacheable speculative prefetch XPU traps, and unmaps WC segment apertures before
 *    PAS_AUTH_AND_RESET hands ownership to LPASS.
 */
#include "sensors.h"
#include "../platform/lock.h"
#include "../platform/pkg_dir.h"

#define CMD_DB_PHYS           0x81C60000ULL
#define CMD_DB_SIZE           0x00020000u
#define CMD_DB_MAGIC          0x0C0330DBu

#define RSC_PHYS              0x16520000ULL
#define RSC_SIZE              0x00003000u
#define RSC_TCS_OFF           0x0D00u
#define RSC_TCS_STRIDE        0x02A0u
#define RSC_ACTIVE_TCS        3u
#define RSC_IRQ_ENABLE        0x00u
#define RSC_IRQ_STATUS        0x04u
#define RSC_IRQ_CLEAR         0x08u
#define RSC_AMC_ENABLE        (1u << 16)
#define RSC_AMC_TRIGGER       (1u << 24)
#define RSC_MSGID_WRITE_ACK   (8u | (1u << 8) | (1u << 16))
#define RSC_MSGID_READ_ACK    (8u | (1u << 8))
#define RSC_CMD_DONE          ((1u << 8) | (1u << 16))
#define BCM_TCS_UNVOTE        (1u << 30) /* commit=1, valid=0 */

#define QMP_PHYS              0x0C300000ULL
#define QMP_SIZE              0x00000400u
#define QMP_MAP_SIZE          0x00001000u
#define QMP_MAGIC             0x4D41494Cu
#define QMP_STATE_UP          0x0000FFFFu
#define QMP_MSG_LEN           64u

#define ADSP_DTB_PAS_ID       0x24u
#define ADSP_DTB_MEM_PHYS     0x9ED80000ULL
#define ADSP_DTB_MEM_SIZE     0x00080000u

#define ADSP_PAS_ID           0x01u
#define ADSP_MEM_PHYS         0x9EE00000ULL
#define ADSP_MEM_SIZE         0x04580000u

#define MDT_TYPE_MASK         (7u << 24)
#define MDT_TYPE_HASH         (2u << 24)
#define MDT_RELOCATABLE       (1u << 27)
#define ELF_PT_LOAD           1u

#define BCM_TCS_CMD(x, y)     ((1u << 30) | (1u << 29) | (((x) & 0x3FFFu) << 14) | ((y) & 0x3FFFu))

/* SMCCC / QCOM SCM constants from dada_linux drivers/firmware/qcom/qcom_scm.h */
#define QCOM_SCM_STD_FNID(s, c)  (0x42000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))
#define QCOM_SCM_FAST_FNID(s, c) (0xC2000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))

#define QCOM_SCM_FN_PAS_INIT_IMAGE     QCOM_SCM_STD_FNID(0x02u, 0x01u) /* 0x42000201 */
#define QCOM_SCM_FN_PAS_MEM_SETUP      QCOM_SCM_STD_FNID(0x02u, 0x02u) /* 0x42000202 */
#define QCOM_SCM_FN_PAS_AUTH_AND_RESET QCOM_SCM_STD_FNID(0x02u, 0x05u) /* 0x42000205 */
#define QCOM_SCM_FN_MP_ASSIGN          QCOM_SCM_STD_FNID(0x0Cu, 0x16u) /* 0x42000C16 */
#define QCOM_SCM_FN_WAITQ_ACK          QCOM_SCM_STD_FNID(0x24u, 0x01u) /* 0x42002401 */
#define QCOM_SCM_FN_WAITQ_RESUME       QCOM_SCM_STD_FNID(0x24u, 0x02u) /* 0x42002402 */
#define QCOM_SCM_FN_WAITQ_GET_WQ_CTX   QCOM_SCM_FAST_FNID(0x24u, 0x03u) /* 0xC2002403 */
#define QCOM_SCM_MP_ASSIGN_ARGINFO     0x1117ULL
#define QCOM_SCM_VMID_HLOS             0x03u
#define QCOM_SCM_VMID_ADSP_HEAP_0      0x16u /* live.dtb qcom,fastrpc qcom,vmids = <0x16 0x25> */
#define QCOM_SCM_VMID_ADSP_HEAP_1      0x25u
#define QCOM_SCM_PERM_RWX              0x07u
#define ADSP_REMOTE_HEAP_SIZE          0x00C00000ULL /* live.dtb adsp_heap_region size = 12 MiB */
#define ADSP_REMOTE_HEAP_ALIGN         0x00400000ULL /* live.dtb adsp_heap_region alignment = 4 MiB */
#define ADSP_REMOTE_HEAP_ALLOC_BYTES   0x01000000u   /* 16 MiB contiguous alloc to guarantee 4 MiB alignment */

#define QCOM_SCM_INTERRUPTED   1
#define QCOM_SCM_WAITQ_SLEEP   2
#define QCOM_SCM_WAITQ_WAKE    3
#define QCOM_SCM_V2_EBUSY      (-12)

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
} ADSP_ELF32_EHDR;

typedef struct {
    ULONG Type;
    ULONG Offset;
    ULONG VAddr;
    ULONG PAddr;
    ULONG FileSz;
    ULONG MemSz;
    ULONG Flags;
    ULONG Align;
} ADSP_ELF32_PHDR;
#pragma pack(pop)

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
    BOOLEAN QmpOpen;
} ADSP_HW_MAP;

static volatile LONG gAdspBootBusy = 0;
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

static ULONG Crc32Compute(const UCHAR *data, ULONG len) {
    ULONG crc = 0xFFFFFFFFu;
    for (ULONG i = 0; i < len; i++) {
        crc ^= data[i];
        for (ULONG b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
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

/* Synchronous write-through trace line so any hardware fault leaves exact breadcrumb on disk. */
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

    DECLARE_CONST_UNICODE_STRING(path, L"\\??\\C:\\ProgramData\\Dada\\Sensors\\adsp-boot-trace.txt");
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
    QCOM_SMC_RES *res,
    ds_u32 *interrupted_count)
{
    ULONGLONG cur_fn = fn_id;
    ULONGLONG a6 = 0;
    for (ULONG iter = 0; iter < 500000u; iter++) {
        SmcccSmcQuirk(cur_fn, arginfo, arg0, arg1, arg2, 0, a6, res);
        if ((LONG)res->a0 != QCOM_SCM_INTERRUPTED) return;
        cur_fn = res->a0;
        a6 = res->a6;
        if (interrupted_count) (*interrupted_count)++;
    }
}

static BOOLEAN PollWaitqReady(ULONG target_wq, ds_u32 *interrupted_count) {
    const ULONGLONG bit = 1ULL << (target_wq & 63u);
    for (ULONG poll = 0; poll < 3000u; poll++) {
        if (gWokenWqMask & bit) {
            gWokenWqMask &= ~bit;
            return TRUE;
        }
        for (ULONG drain = 0; drain < 16u; drain++) {
            QCOM_SMC_RES wq_res;
            RtlZeroMemory(&wq_res, sizeof(wq_res));
            SmcDoQuirkLoop(QCOM_SCM_FN_WAITQ_GET_WQ_CTX, 0, 0, 0, 0, &wq_res, interrupted_count);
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

static NTSTATUS QcomScmCall(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    DADA_ADSP_BOOT_REPLY *reply)
{
    PLATFORM_LOCK_GUARD pil_guard;
    RtlZeroMemory(&pil_guard, sizeof(pil_guard));
    NTSTATUS lock_st = PlatformPilLockAcquire(&pil_guard);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    NTSTATUS final_st = STATUS_DEVICE_BUSY;
    for (ULONG busy_try = 0; busy_try <= 20u; busy_try++) {
        ULONGLONG cur_fn = fn_id;
        ULONGLONG cur_info = arginfo;
        ULONGLONG c0 = arg0, c1 = arg1, c2 = arg2;
        QCOM_SMC_RES res;
        RtlZeroMemory(&res, sizeof(res));

        for (ULONG wq_try = 0; wq_try < 500u; wq_try++) {
            SmcDoQuirkLoop(cur_fn, cur_info, c0, c1, c2, &res, &reply->InterruptedRetries);
            if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP && (LONG)res.a0 != QCOM_SCM_WAITQ_WAKE) break;

            BOOLEAN is_wake = ((LONG)res.a0 == QCOM_SCM_WAITQ_WAKE);
            ULONG wq_ctx = (ULONG)res.a1;
            ULONG smc_call_ctx = (ULONG)res.a2;
            if (!is_wake) {
                reply->WaitqSleeps++;
                if (!PollWaitqReady(wq_ctx, &reply->InterruptedRetries)) {
                    /* Even if GET_WQ_CTX was not queued, attempt one resume before failing. */
                    PasSleepMs(2);
                }
            }
            cur_fn = is_wake ? QCOM_SCM_FN_WAITQ_ACK : QCOM_SCM_FN_WAITQ_RESUME;
            cur_info = 1ULL;
            c0 = smc_call_ctx;
            c1 = 0;
            c2 = 0;
        }

        reply->ScmRet = (ds_i32)res.a0;
        reply->ScmRes0 = res.a1;
        reply->ScmRes1 = res.a2;
        reply->ScmRes2 = res.a3;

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

/* Cmd-DB / RPMh / QMP power & interconnect helpers */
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

static NTSTATUS RpmhXferSingle(ADSP_HW_MAP *hw, ULONG address, ULONG *value, BOOLEAN write) {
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

static NTSTATUS RpmhWriteSingle(ADSP_HW_MAP *hw, ULONG address, ULONG value) {
    return RpmhXferSingle(hw, address, &value, TRUE);
}

static NTSTATUS RpmhReadSingle(ADSP_HW_MAP *hw, ULONG address, ULONG *value_out) {
    ULONG v = 0;
    NTSTATUS st = RpmhXferSingle(hw, address, &v, FALSE);
    if (NT_SUCCESS(st) && value_out) *value_out = v;
    return st;
}

static NTSTATUS VoteArcRail(ADSP_HW_MAP *hw, const CHAR *name) {
    ULONG addr = CmdDbAddr(hw->CmdDb, name);
    ULONG count = min((ULONG)(CmdDbAuxLen(hw->CmdDb, name) / 2u), 16u);
    for (ULONG lvl = 1; lvl < count; lvl++) {
        if (CmdDbAuxWord(hw->CmdDb, name, lvl) == 0) {
            count = lvl;
            break;
        }
    }
    if (!addr || !count) return STATUS_NOT_FOUND;
    return RpmhWriteSingle(hw, addr, count - 1u);
}

static BOOLEAN QmpWait32(PUCHAR qmp, ULONG off, ULONG val) {
    for (ULONG i = 0; i < 1000u; i++) {
        if (MmioRd32(qmp, off) == val) return TRUE;
        PasSleepMs(1);
    }
    return FALSE;
}

static NTSTATUS QmpOpenAndSendLoadState(ADSP_HW_MAP *hw) {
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
        MmioWr32(hw->Ipcc, DADA_IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x28u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
        MmioWr32(hw->Qmp, 0x2Cu, QMP_STATE_UP);
        MmioWr32(hw->Ipcc, DADA_IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x14u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
        MmioWr32(hw->Qmp, 0x18u, QMP_STATE_UP);
        MmioWr32(hw->Ipcc, DADA_IPCC_SEND_ID, 0);
        if (!QmpWait32(hw->Qmp, 0x30u, QMP_STATE_UP)) { st = STATUS_IO_TIMEOUT; goto out; }
    }

    static const CHAR msg[] = "{class: image, res: load_state, name: adsp, val: on}";
    ULONG words[QMP_MSG_LEN / sizeof(ULONG)];
    RtlZeroMemory(words, sizeof(words));
    RtlCopyMemory(words, msg, sizeof(msg) - 1u);
    ULONG mbox = MmioRd32(hw->Qmp, 0x38u);
    for (ULONG w = 0; w < RTL_NUMBER_OF(words); w++) {
        MmioWr32(hw->Qmp, mbox + sizeof(ULONG) * (w + 1u), words[w]);
    }
    MmioWr32(hw->Qmp, mbox, QMP_MSG_LEN);
    (VOID)MmioRd32(hw->Qmp, mbox);
    MmioWr32(hw->Ipcc, DADA_IPCC_SEND_ID, 0);
    if (!QmpWait32(hw->Qmp, mbox, 0)) {
        MmioWr32(hw->Qmp, mbox, 0);
        st = STATUS_IO_TIMEOUT;
        goto out;
    }

out:
    PlatformLockRelease(&guard);
    return st;
}

static NTSTATUS OpenFirmwareFile(const WCHAR *dir_prefix, const WCHAR *leaf, HANDLE *out_handle, ULONGLONG *out_size) {
    WCHAR full[160];
    ULONG pos = 0;
    for (ULONG i = 0; dir_prefix[i] && pos + 2 < RTL_NUMBER_OF(full); i++) full[pos++] = dir_prefix[i];
    full[pos++] = L'\\';
    for (ULONG i = 0; leaf[i] && pos + 1 < RTL_NUMBER_OF(full); i++) full[pos++] = leaf[i];
    full[pos] = 0;

    UNICODE_STRING us;
    RtlInitUnicodeString(&us, full);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &us, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    HANDLE h = NULL;
    NTSTATUS st = ZwCreateFile(&h, FILE_GENERIC_READ, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                               FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                               NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st)) {
        ZwClose(h);
        return st;
    }
    *out_handle = h;
    *out_size = (ULONGLONG)fsi.EndOfFile.QuadPart;
    return STATUS_SUCCESS;
}

static NTSTATUS StreamSegmentToMapped(const WCHAR *dir_prefix, const WCHAR *stem, ULONG index, PUCHAR dst, ULONG expected_size) {
    WCHAR leaf[32];
    ULONG pos = 0;
    for (ULONG i = 0; stem[i] && pos + 6 < RTL_NUMBER_OF(leaf); i++) leaf[pos++] = stem[i];
    leaf[pos++] = L'.';
    leaf[pos++] = L'b';
    leaf[pos++] = (WCHAR)(L'0' + ((index / 10u) % 10u));
    leaf[pos++] = (WCHAR)(L'0' + (index % 10u));
    leaf[pos] = 0;

    HANDLE h = NULL;
    ULONGLONG fsize = 0;
    NTSTATUS st = OpenFirmwareFile(dir_prefix, leaf, &h, &fsize);
    if (!NT_SUCCESS(st)) return st;
    if (fsize != expected_size) {
        ZwClose(h);
        return STATUS_DATA_ERROR;
    }

    const ULONG chunk_cap = 0x40000u; /* 256 KB scratch chunk */
    PUCHAR scratch = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, min(expected_size, chunk_cap), 'SdaD');
    if (!scratch) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONG done = 0;
    while (done < expected_size) {
        ULONG ask = min(expected_size - done, chunk_cap);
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

    ExFreePoolWithTag(scratch, 'SdaD');
    ZwClose(h);
    return st;
}

static NTSTATUS PilLoadAndAuth(
    const WCHAR *dir_prefix,
    const WCHAR *stem,
    ULONG pas_id,
    ULONGLONG mem_phys,
    ULONG mem_size,
    ULONG base_step,
    PUCHAR *retained_meta,
    ULONG *retained_meta_size,
    DADA_ADSP_BOOT_REPLY *reply)
{
    *retained_meta = NULL;
    *retained_meta_size = 0;
    WCHAR mdt_name[32];
    ULONG pos = 0;
    for (ULONG i = 0; stem[i] && pos + 6 < RTL_NUMBER_OF(mdt_name); i++) mdt_name[pos++] = stem[i];
    mdt_name[pos++] = L'.'; mdt_name[pos++] = L'm'; mdt_name[pos++] = L'd'; mdt_name[pos++] = L't';
    mdt_name[pos] = 0;

    reply->Step = base_step;
    HANDLE h_mdt = NULL;
    ULONGLONG mdt_fsize = 0;
    NTSTATUS st = OpenFirmwareFile(dir_prefix, mdt_name, &h_mdt, &mdt_fsize);
    if (!NT_SUCCESS(st)) return st;
    if (mdt_fsize < sizeof(ADSP_ELF32_EHDR) || mdt_fsize > 0x10000u) {
        ZwClose(h_mdt);
        return STATUS_DATA_ERROR;
    }

    ULONG mdt_size = (ULONG)mdt_fsize;
    PUCHAR mdt = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, mdt_size, 'SdaD');
    if (!mdt) {
        ZwClose(h_mdt);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    st = ZwReadFile(h_mdt, NULL, NULL, NULL, &iosb, mdt, mdt_size, NULL, NULL);
    ZwClose(h_mdt);
    if (!NT_SUCCESS(st) || iosb.Information != mdt_size) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return NT_SUCCESS(st) ? STATUS_DATA_ERROR : st;
    }

    ULONG crc = Crc32Compute(mdt, mdt_size);
    if (pas_id == ADSP_DTB_PAS_ID) reply->DtbCrc32 = crc;
    else reply->AdspCrc32 = crc;

    const ADSP_ELF32_EHDR *ehdr = (const ADSP_ELF32_EHDR *)mdt;
    if (*(const ULONG *)ehdr->Ident != 0x464C457Fu || ehdr->Ident[4] != 1u || ehdr->Ident[5] != 1u ||
        (ehdr->PhOff & 3u) != 0 || ehdr->PhEntSize != sizeof(ADSP_ELF32_PHDR) || ehdr->PhNum < 2u ||
        (ULONGLONG)ehdr->PhOff + (ULONGLONG)ehdr->PhNum * sizeof(ADSP_ELF32_PHDR) > mdt_size) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return STATUS_DATA_ERROR;
    }

    const ADSP_ELF32_PHDR *phdrs = (const ADSP_ELF32_PHDR *)(mdt + ehdr->PhOff);
    ULONG hash_idx = 0;
    for (ULONG i = 1; i < ehdr->PhNum; i++) {
        if ((phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH) {
            hash_idx = i;
            break;
        }
    }
    if (phdrs[0].Type == ELF_PT_LOAD || hash_idx == 0 ||
        phdrs[0].FileSz < ehdr->PhOff + (ULONG)ehdr->PhNum * sizeof(ADSP_ELF32_PHDR)) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return STATUS_DATA_ERROR;
    }

    ULONG meta_size = phdrs[0].FileSz + phdrs[hash_idx].FileSz;
    if (meta_size != mdt_size) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return STATUS_DATA_ERROR;
    }

    ULONGLONG min_addr = MAXULONGLONG, max_addr = 0;
    BOOLEAN relocate = FALSE;
    for (ULONG i = 0; i < ehdr->PhNum; i++) {
        if (phdrs[i].Type != ELF_PT_LOAD || (phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH || phdrs[i].MemSz == 0) {
            continue;
        }
        if (phdrs[i].FileSz > phdrs[i].MemSz || (phdrs[i].PAddr & 3u) != 0) {
            ExFreePoolWithTag(mdt, 'SdaD');
            return STATUS_DATA_ERROR;
        }
        if (phdrs[i].Flags & MDT_RELOCATABLE) relocate = TRUE;
        if (phdrs[i].PAddr < min_addr) min_addr = phdrs[i].PAddr;
        ULONGLONG seg_end = ((ULONGLONG)phdrs[i].PAddr + phdrs[i].MemSz + 0xFFFu) & ~0xFFFULL;
        if (seg_end > max_addr) max_addr = seg_end;
    }
    ULONGLONG reloc = relocate ? min_addr : mem_phys;
    if (!relocate || max_addr <= min_addr || (max_addr - reloc) > mem_size) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return STATUS_BUFFER_OVERFLOW;
    }

    ULONG meta_alloc = (meta_size + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR meta_buf = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(meta_alloc, low, high, boundary, MmNonCached);
    if (!meta_buf) {
        ExFreePoolWithTag(mdt, 'SdaD');
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(meta_buf, meta_alloc);
    RtlCopyMemory(meta_buf, mdt, meta_size);
    KeMemoryBarrier();
    PHYSICAL_ADDRESS meta_phys = MmGetPhysicalAddress(meta_buf);

    /* 1. PAS_INIT_IMAGE (0x42000201, arginfo=0x82: VAL pas_id, RW mdata_phys) */
    reply->Step = base_step + 1u;
    TraceStep("before_PAS_INIT", reply->Step, pas_id, (ULONGLONG)meta_phys.QuadPart, 0);
    st = QcomScmCall(QCOM_SCM_FN_PAS_INIT_IMAGE, 0x82ULL, pas_id, (ULONGLONG)meta_phys.QuadPart, 0, reply);
    TraceStep("after_PAS_INIT", reply->Step, pas_id, reply->ScmRes0, reply->ScmRet);
    if (!NT_SUCCESS(st)) goto out;

    /* 2. PAS_MEM_SETUP (0x42000202, arginfo=0x03: VAL pas_id, VAL mem_phys, VAL span) */
    reply->Step = base_step + 2u;
    TraceStep("before_PAS_MEM_SETUP", reply->Step, pas_id, mem_phys, 0);
    st = QcomScmCall(QCOM_SCM_FN_PAS_MEM_SETUP, 0x03ULL, pas_id, mem_phys, max_addr - min_addr, reply);
    TraceStep("after_PAS_MEM_SETUP", reply->Step, pas_id, max_addr - min_addr, reply->ScmRet);
    if (!NT_SUCCESS(st)) goto out;

    /* 3. Load split segments into WC mapping and unmap BEFORE PAS_AUTH_AND_RESET */
    reply->Step = base_step + 3u;
    PHYSICAL_ADDRESS seg_pa = { .QuadPart = (LONGLONG)mem_phys };
    PUCHAR mapped = (PUCHAR)MmMapIoSpaceEx(seg_pa, mem_size, PAGE_READWRITE | PAGE_WRITECOMBINE);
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
            st = StreamSegmentToMapped(dir_prefix, stem, i, mapped + off, phdrs[i].FileSz);
            if (!NT_SUCCESS(st)) break;
        }
        if (phdrs[i].MemSz > phdrs[i].FileSz) {
            RtlZeroMemory(mapped + off + phdrs[i].FileSz, phdrs[i].MemSz - phdrs[i].FileSz);
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(mapped, mem_size);
    TraceStep("after_segments", reply->Step, pas_id, mem_phys, (LONG)st);
    if (!NT_SUCCESS(st)) goto out;

    /* 4. PAS_AUTH_AND_RESET (0x42000205, arginfo=0x01: VAL pas_id) */
    reply->Step = base_step + 4u;
    TraceStep("before_PAS_AUTH_RESET", reply->Step, pas_id, 0, 0);
    st = QcomScmCall(QCOM_SCM_FN_PAS_AUTH_AND_RESET, 0x01ULL, pas_id, 0, 0, reply);
    TraceStep("after_PAS_AUTH_RESET", reply->Step, pas_id, reply->ScmRes0, reply->ScmRet);

out:
    if (NT_SUCCESS(st)) {
        *retained_meta = meta_buf;
        *retained_meta_size = meta_alloc;
    } else {
        MmFreeContiguousMemorySpecifyCache(meta_buf, meta_alloc, MmNonCached);
    }
    ExFreePoolWithTag(mdt, 'SdaD');
    return st;
}

NTSTATUS DadaAdspBootFromWindows(DADA_ADSP_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->Step = 1u;
        reply->NtStatus = (ds_i32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }
    BOOLEAN adsp_handover_done = FALSE;
    if (DadaTransportIsAdspReady()) {
        reply->Step = 100u;
        reply->NtStatus = (ds_i32)STATUS_SUCCESS;
        return STATUS_SUCCESS;
    }
    if (InterlockedCompareExchange(&gAdspBootBusy, 1, 0) != 0) {
        reply->Step = 2u;
        reply->NtStatus = (ds_i32)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    /* Search order: external (C:\ProgramData\Dada\Sensors\adsp) -> DadaFirmware (%13%\sensors\adsp) -> own %13%\adsp. */
    WCHAR fw_adsp_dir[DADA_PKG_DIR_MAX_CHARS];
    WCHAR pkg_adsp_dir[DADA_PKG_DIR_MAX_CHARS];
    const WCHAR *kDirs[4];
    ULONG kDirCount = 0u;
    kDirs[kDirCount++] = L"\\??\\C:\\ProgramData\\Dada\\Sensors\\adsp";
    if (DadaFwDirBuildPath(L"sensors\\adsp", fw_adsp_dir, RTL_NUMBER_OF(fw_adsp_dir))) {
        kDirs[kDirCount++] = fw_adsp_dir;
    }
    if (DadaPkgDirBuildPath(L"adsp", pkg_adsp_dir, RTL_NUMBER_OF(pkg_adsp_dir))) {
        kDirs[kDirCount++] = pkg_adsp_dir;
    }
    kDirs[kDirCount++] = L"\\??\\C:\\Dada\\SensorsDeploy\\esp-adsp";
    const WCHAR *chosen_dir = NULL;
    for (ULONG i = 0; i < kDirCount; i++) {
        HANDLE h = NULL;
        ULONGLONG sz = 0;
        if (NT_SUCCESS(OpenFirmwareFile(kDirs[i], L"adsp.mdt", &h, &sz))) {
            ZwClose(h);
            if (NT_SUCCESS(OpenFirmwareFile(kDirs[i], L"adsp_dtb.mdt", &h, &sz))) {
                ZwClose(h);
                chosen_dir = kDirs[i];
                break;
            }
        }
    }
    if (!chosen_dir) {
        InterlockedExchange(&gAdspBootBusy, 0);
        reply->Step = 3u;
        reply->NtStatus = (ds_i32)STATUS_OBJECT_NAME_NOT_FOUND;
        return STATUS_OBJECT_NAME_NOT_FOUND;
    }

    typedef struct {
        const CHAR *Name;
        ULONG Addr;
        ULONG Orig;
        BOOLEAN Saved;
        BOOLEAN Voted;
        BOOLEAN DropToZero;
    } ADSP_PROXY_SLOT;
    ADSP_PROXY_SLOT arc_slots[2] = {
        { "lcx.lvl", 0, 0, FALSE, FALSE, TRUE }, /* Dedicated LPASS rail: unvote to 0 after handover */
        { "lmx.lvl", 0, 0, FALSE, FALSE, TRUE }, /* Dedicated LPASS rail: unvote to 0 after handover */
    };
    ADSP_PROXY_SLOT bcm_slots[4];
    RtlZeroMemory(bcm_slots, sizeof(bcm_slots));
    PUCHAR dtb_meta = NULL, adsp_meta = NULL;
    ULONG dtb_meta_sz = 0, adsp_meta_sz = 0;

    ADSP_HW_MAP hw;
    RtlZeroMemory(&hw, sizeof(hw));
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = CMD_DB_PHYS;
    hw.CmdDb = (PUCHAR)MmMapIoSpaceEx(pa, CMD_DB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = RSC_PHYS;
    hw.Rsc = (PUCHAR)MmMapIoSpaceEx(pa, RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = QMP_PHYS;
    hw.Qmp = (PUCHAR)MmMapIoSpaceEx(pa, QMP_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = DADA_IPCC_PHYS;
    hw.Ipcc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);

    NTSTATUS st = STATUS_SUCCESS;
    if (!hw.CmdDb || !hw.Rsc || !hw.Qmp || !hw.Ipcc) {
        reply->Step = 4u;
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }

    reply->Step = 10u;
    TraceStep("before_QMP_load_state", reply->Step, 0, 0, 0);
    st = QmpOpenAndSendLoadState(&hw);
    TraceStep("after_QMP_load_state", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 11u;
    arc_slots[0].Addr = CmdDbAddr(hw.CmdDb, "lcx.lvl");
    st = VoteArcRail(&hw, "lcx.lvl");
    if (NT_SUCCESS(st)) arc_slots[0].Voted = TRUE;
    TraceStep("after_lcx", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 12u;
    arc_slots[1].Addr = CmdDbAddr(hw.CmdDb, "lmx.lvl");
    st = VoteArcRail(&hw, "lmx.lvl");
    if (NT_SUCCESS(st)) arc_slots[1].Voted = TRUE;
    TraceStep("after_lmx", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    static const struct { const CHAR *Name; ULONG Val; BOOLEAN DropToZero; } kBcms[] = {
        { "LP0", 0x80u, TRUE  }, { "CE0", 0x80u, TRUE  },
        { "SN3", 0x80u, TRUE  }, { "SH1", 1u,    FALSE }
    };
    _Static_assert(RTL_NUMBER_OF(kBcms) == RTL_NUMBER_OF(bcm_slots), "bcm_slots size");
    reply->Step = 13u;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kBcms); i++) {
        ULONG addr = CmdDbAddr(hw.CmdDb, kBcms[i].Name);
        bcm_slots[i].Name = kBcms[i].Name;
        bcm_slots[i].Addr = addr;
        bcm_slots[i].DropToZero = kBcms[i].DropToZero;
        if (!addr) { st = STATUS_NOT_FOUND; break; }
        if (!kBcms[i].DropToZero && NT_SUCCESS(RpmhReadSingle(&hw, addr, &bcm_slots[i].Orig))) {
            bcm_slots[i].Saved = TRUE;
        }
        st = RpmhWriteSingle(&hw, addr, BCM_TCS_CMD(kBcms[i].Val, kBcms[i].Val));
        if (NT_SUCCESS(st)) bcm_slots[i].Voted = TRUE;
        if (!NT_SUCCESS(st)) break;
    }
    TraceStep("after_BCMs", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    st = PilLoadAndAuth(chosen_dir, L"adsp_dtb", ADSP_DTB_PAS_ID, ADSP_DTB_MEM_PHYS, ADSP_DTB_MEM_SIZE,
                        20u, &dtb_meta, &dtb_meta_sz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    st = PilLoadAndAuth(chosen_dir, L"adsp", ADSP_PAS_ID, ADSP_MEM_PHYS, ADSP_MEM_SIZE,
                        30u, &adsp_meta, &adsp_meta_sz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 40u;
    DadaTransportWake();
    /* Wait up to 5 seconds for BOTH live GLINK VERSION_ACK (VersionReady) and SMP2P
     * ready+handover (0x6) before releasing LPASS proxy votes (lcx/lmx/LP0).
     * Never unvote on mere SMEM RX item creation, which occurs mid-boot before ADSP DRV takeover. */
    ULONG smp2p_bits = 0u;
    ULONG ready_ticks = 0u;
    for (ULONG w = 0; w < 250u; w++) {
        if ((w % 5u) == 0u) DadaTransportWake();
        BOOLEAN ver_ready = DadaTransportIsAdspReady();
        smp2p_bits = DadaTransportReadAdspSmp2pBits();
        if (ver_ready) {
            ready_ticks++;
            if (((smp2p_bits & 0x6u) == 0x6u && ready_ticks >= 15u) || ready_ticks >= 50u) {
                adsp_handover_done = TRUE;
                break;
            }
        }
        PasSleepMs(20);
    }
    TraceStep("ADSP_PAS_COMPLETE", reply->Step, reply->DtbCrc32, reply->AdspCrc32,
              (LONG)(((DadaTransportIsAdspReady() ? 1u : 0u) << 16) | (smp2p_bits & 0xFFFFu)));

cleanup:
    /* Release ADSP boot-time RPMh proxy votes ONLY after confirmed GLINK+handover
     * (or on boot failure). If ADSP booted but handover timed out, keep LPASS rails/LP0
     * voted and only drop PIL boot-only BCMs (CE0/SN3) + restore SH1. */
    if (hw.CmdDb && hw.Rsc) {
        BOOLEAN drop_lpass = (!NT_SUCCESS(st)) || adsp_handover_done;
        ULONG unvoted_bcm = 0, unvoted_arc = 0;
        for (ULONG i = 0; i < RTL_NUMBER_OF(bcm_slots); i++) {
            if (!bcm_slots[i].Voted || !bcm_slots[i].Addr) continue;
            if (!drop_lpass && bcm_slots[i].Name && bcm_slots[i].Name[0] == 'L' && bcm_slots[i].Name[1] == 'P') {
                continue;
            }
            if (bcm_slots[i].DropToZero) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, BCM_TCS_UNVOTE))) unvoted_bcm++;
            } else if (bcm_slots[i].Saved) {
                ULONG restore = bcm_slots[i].Orig | BCM_TCS_UNVOTE;
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, restore))) unvoted_bcm++;
            }
        }
        if (drop_lpass) {
            for (LONG i = (LONG)RTL_NUMBER_OF(arc_slots) - 1; i >= 0; i--) {
                if (!arc_slots[i].Voted || !arc_slots[i].Addr) continue;
                if (arc_slots[i].DropToZero) {
                    if (NT_SUCCESS(RpmhWriteSingle(&hw, arc_slots[i].Addr, 0u))) unvoted_arc++;
                }
            }
        }
        if (unvoted_arc || unvoted_bcm) {
            ULONG post_smp2p = DadaTransportReadAdspSmp2pBits();
            TraceStep("after_proxy_unvote", 41u, unvoted_arc, unvoted_bcm,
                      (LONG)(((DadaTransportIsAdspReady() ? 1u : 0u) << 16) | (post_smp2p & 0xFFFFu)));
        }
    }
    if (adsp_meta) MmFreeContiguousMemorySpecifyCache(adsp_meta, adsp_meta_sz, MmNonCached);
    if (dtb_meta) MmFreeContiguousMemorySpecifyCache(dtb_meta, dtb_meta_sz, MmNonCached);
    if (hw.Ipcc) MmUnmapIoSpace(hw.Ipcc, PAGE_SIZE);
    if (hw.Qmp) MmUnmapIoSpace(hw.Qmp, QMP_MAP_SIZE);
    if (hw.Rsc) MmUnmapIoSpace(hw.Rsc, RSC_SIZE);
    if (hw.CmdDb) MmUnmapIoSpace(hw.CmdDb, CMD_DB_SIZE);
    reply->NtStatus = (ds_i32)st;
    InterlockedExchange(&gAdspBootBusy, 0);
    return st;
}

#pragma pack(push, 1)
typedef struct {
    ULONGLONG MemAddr;
    ULONGLONG MemSize;
} ADSP_SCM_MEM_MAP_INFO;

typedef struct {
    ULONG Vmid;
    ULONG Perm;
    ULONGLONG Ctx;
    ULONG CtxSize;
    ULONG Reserved;
} ADSP_SCM_DST_VM_PERM;
#pragma pack(pop)

C_ASSERT(sizeof(ADSP_SCM_MEM_MAP_INFO) == 16);
C_ASSERT(sizeof(ADSP_SCM_DST_VM_PERM) == 24);

static ULONGLONG gAudioHeapPhys = 0ULL;
static BOOLEAN gAudioHeapSent = FALSE;
static volatile LONG gAudioHeapBusy = 0;

static NTSTATUS OpenRuntimeHeapKey(HANDLE *key_out) {
    *key_out = NULL;
    DECLARE_CONST_UNICODE_STRING(path, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\dada_sensors\\RuntimeHeap");
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, (PUNICODE_STRING)&path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    ULONG disp = 0;
    return ZwCreateKey(key_out, KEY_READ | KEY_WRITE, &oa, 0, NULL, REG_OPTION_VOLATILE, &disp);
}

static BOOLEAN QueryRegDword(HANDLE key, PCWSTR name, ULONG *val_out) {
    UNICODE_STRING vn;
    RtlInitUnicodeString(&vn, name);
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 16];
    ULONG ret = 0;
    NTSTATUS st = ZwQueryValueKey(key, &vn, KeyValuePartialInformation, buf, sizeof(buf), &ret);
    if (!NT_SUCCESS(st)) return FALSE;
    KEY_VALUE_PARTIAL_INFORMATION *pi = (KEY_VALUE_PARTIAL_INFORMATION *)buf;
    if (pi->Type != REG_DWORD || pi->DataLength < sizeof(ULONG)) return FALSE;
    RtlCopyMemory(val_out, pi->Data, sizeof(ULONG));
    return TRUE;
}

static VOID SetRegDword(HANDLE key, PCWSTR name, ULONG val) {
    UNICODE_STRING vn;
    RtlInitUnicodeString(&vn, name);
    (VOID)ZwSetValueKey(key, &vn, 0, REG_DWORD, &val, sizeof(val));
}

static VOID SmcDoQuirkLoop4(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    QCOM_SMC_RES *res)
{
    ULONGLONG cur_fn = fn_id;
    ULONGLONG a6 = 0;
    for (ULONG iter = 0; iter < 500000u; iter++) {
        SmcccSmcQuirk(cur_fn, arginfo, arg0, arg1, arg2, arg3, a6, res);
        if ((LONG)res->a0 != QCOM_SCM_INTERRUPTED) return;
        cur_fn = res->a0;
        a6 = res->a6;
    }
}

static NTSTATUS QcomScmAssignAudioHeap(ULONGLONG mem_phys, ULONGLONG mem_size) {
    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR page = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, low, high, boundary, MmNonCached);
    if (!page) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(page, PAGE_SIZE);

    ULONGLONG page_phys = (ULONGLONG)MmGetPhysicalAddress(page).QuadPart;
    ULONG src_vm[1] = { QCOM_SCM_VMID_HLOS };
    ADSP_SCM_DST_VM_PERM dst[2];
    RtlZeroMemory(dst, sizeof(dst));
    dst[0].Vmid = QCOM_SCM_VMID_ADSP_HEAP_0;
    dst[0].Perm = QCOM_SCM_PERM_RWX;
    dst[1].Vmid = QCOM_SCM_VMID_ADSP_HEAP_1;
    dst[1].Perm = QCOM_SCM_PERM_RWX;

    const ULONG off_src = 0x000u;
    const ULONG off_map = 0x040u;
    const ULONG off_dst = 0x080u;
    const ULONG off_ext = 0x100u;

    RtlCopyMemory(page + off_src, src_vm, sizeof(src_vm));
    ADSP_SCM_MEM_MAP_INFO *mi = (ADSP_SCM_MEM_MAP_INFO *)(page + off_map);
    mi->MemAddr = mem_phys;
    mi->MemSize = mem_size;
    RtlCopyMemory(page + off_dst, dst, sizeof(dst));

    ULONGLONG *ext = (ULONGLONG *)(page + off_ext);
    ext[0] = (ULONGLONG)sizeof(src_vm);
    ext[1] = page_phys + off_dst;
    ext[2] = (ULONGLONG)sizeof(dst);
    ext[3] = 0ULL;
    KeMemoryBarrier();

    NTSTATUS st = STATUS_DEVICE_BUSY;
    for (ULONG busy_try = 0; busy_try <= 20u; busy_try++) {
        ULONGLONG cur_fn = QCOM_SCM_FN_MP_ASSIGN;
        ULONGLONG cur_info = QCOM_SCM_MP_ASSIGN_ARGINFO;
        ULONGLONG c0 = page_phys + off_map;
        ULONGLONG c1 = (ULONGLONG)sizeof(ADSP_SCM_MEM_MAP_INFO);
        ULONGLONG c2 = page_phys + off_src;
        ULONGLONG c3 = page_phys + off_ext;
        QCOM_SMC_RES res;
        RtlZeroMemory(&res, sizeof(res));

        for (ULONG wq_try = 0; wq_try < 500u; wq_try++) {
            SmcDoQuirkLoop4(cur_fn, cur_info, c0, c1, c2, c3, &res);
            if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP) break;
            ULONG wq_ctx = (ULONG)res.a1;
            ULONG smc_call_ctx = (ULONG)res.a2;
            if (!PollWaitqReady(wq_ctx, NULL)) PasSleepMs(2);
            cur_fn = QCOM_SCM_FN_WAITQ_RESUME;
            cur_info = 1ULL;
            c0 = smc_call_ctx;
            c1 = c2 = c3 = 0ULL;
        }
        if ((LONG)res.a0 == QCOM_SCM_V2_EBUSY) {
            PasSleepMs(30);
            continue;
        }
        st = ((LONG)res.a0 == 0 && res.a1 == 0) ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
        break;
    }

    MmFreeContiguousMemorySpecifyCache(page, PAGE_SIZE, MmNonCached);
    return st;
}

NTSTATUS DadaAdspEnsureAudioRemoteHeap(ULONGLONG *phys_out, ULONGLONG *size_out, BOOLEAN *already_sent_out) {
    if (!phys_out || !size_out || !already_sent_out) return STATUS_INVALID_PARAMETER;
    *phys_out = 0ULL;
    *size_out = 0ULL;
    *already_sent_out = FALSE;

    if (InterlockedCompareExchange(&gAudioHeapBusy, 1, 0) != 0) {
        return STATUS_DEVICE_BUSY;
    }

    NTSTATUS st = STATUS_SUCCESS;
    HANDLE reg_key = NULL;
    if (gAudioHeapPhys == 0ULL && NT_SUCCESS(OpenRuntimeHeapKey(&reg_key))) {
        ULONG lo = 0, hi = 0, sent = 0;
        if (QueryRegDword(reg_key, L"PhysLow", &lo) && QueryRegDword(reg_key, L"PhysHigh", &hi)) {
            ULONGLONG p = ((ULONGLONG)hi << 32) | (ULONGLONG)lo;
            if (p != 0ULL) {
                gAudioHeapPhys = p;
                if (QueryRegDword(reg_key, L"Sent", &sent) && sent != 0u) {
                    gAudioHeapSent = TRUE;
                }
            }
        }
        ZwClose(reg_key);
        reg_key = NULL;
    }

    if (gAudioHeapPhys == 0ULL) {
        PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
        PUCHAR raw = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(
            ADSP_REMOTE_HEAP_ALLOC_BYTES, low, high, boundary, MmNonCached);
        if (!raw) {
            st = STATUS_INSUFFICIENT_RESOURCES;
            goto out;
        }
        RtlZeroMemory(raw, ADSP_REMOTE_HEAP_ALLOC_BYTES);
        KeMemoryBarrier();

        ULONGLONG raw_phys = (ULONGLONG)MmGetPhysicalAddress(raw).QuadPart;
        ULONGLONG aligned_phys = (raw_phys + ADSP_REMOTE_HEAP_ALIGN - 1ULL) & ~(ADSP_REMOTE_HEAP_ALIGN - 1ULL);
        if (aligned_phys + ADSP_REMOTE_HEAP_SIZE > raw_phys + ADSP_REMOTE_HEAP_ALLOC_BYTES ||
            aligned_phys + ADSP_REMOTE_HEAP_SIZE > 0x100000000ULL) {
            MmFreeContiguousMemorySpecifyCache(raw, ADSP_REMOTE_HEAP_ALLOC_BYTES, MmNonCached);
            st = STATUS_CONFLICTING_ADDRESSES;
            goto out;
        }

        /* Transfer XPU ownership of the 4 MiB-aligned 12 MiB slice to ADSP VMIDs {0x16, 0x25} (RWX).
         * On success, retain the backing allocation permanently for this boot so HLOS never touches it. */
        st = QcomScmAssignAudioHeap(aligned_phys, ADSP_REMOTE_HEAP_SIZE);
        if (!NT_SUCCESS(st)) {
            MmFreeContiguousMemorySpecifyCache(raw, ADSP_REMOTE_HEAP_ALLOC_BYTES, MmNonCached);
            goto out;
        }
        gAudioHeapPhys = aligned_phys;
        gAudioHeapSent = FALSE;
        if (NT_SUCCESS(OpenRuntimeHeapKey(&reg_key))) {
            SetRegDword(reg_key, L"PhysLow", (ULONG)aligned_phys);
            SetRegDword(reg_key, L"PhysHigh", (ULONG)(aligned_phys >> 32));
            SetRegDword(reg_key, L"Sent", 0u);
            ZwClose(reg_key);
        }
    }

    *phys_out = gAudioHeapPhys;
    *size_out = ADSP_REMOTE_HEAP_SIZE;
    *already_sent_out = gAudioHeapSent;

out:
    InterlockedExchange(&gAudioHeapBusy, 0);
    return st;
}

VOID DadaAdspMarkAudioHeapSent(VOID) {
    gAudioHeapSent = TRUE;
    HANDLE reg_key = NULL;
    if (NT_SUCCESS(OpenRuntimeHeapKey(&reg_key))) {
        SetRegDword(reg_key, L"Sent", 1u);
        ZwClose(reg_key);
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 PASSIVE_LEVEL MPSS PAS + HYP_MEM_PROTECT_ASSIGN loader
 * for Xiaomi 15 (dada, SM8750-AB / Snapdragon X80 on-SoC MPSS).
 *
 * Verified against stock live.dtb + vendor sun_q6v5_pas.c + sun-qcom_scm.c:
 *  - modem_dtb.mdt: PAS 0x26 -> 0x9B000000 (512 KiB)
 *  - modem.mdt:     PAS 0x04 -> 0x8BA00000 (246 MiB)
 *  - DSM1 / DSM2:   0x84A00000 (73 MiB), 0x89300000 (10.5 MiB) -> MSS_MSA (0xF) RW
 *  - RMTFS shmem:   4 MiB <4GB MmNonCached -> HLOS (0x3) + MSS_MSA (0xF) [+ NAV (0x2B)] RW
 *  - Power/QMP:     cx.lvl, mss.lvl, BCMs CE0/SN3/SH1/MC0, QMP load_state="modem"
 */
#include "modem.h"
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

#define MDT_TYPE_MASK           (7u << 24)
#define MDT_TYPE_HASH           (2u << 24)
#define MDT_RELOCATABLE         (1u << 27)
#define ELF_PT_LOAD             1u

#define BCM_TCS_CMD(x, y)       ((1u << 30) | (1u << 29) | (((x) & 0x3FFFu) << 14) | ((y) & 0x3FFFu))

#define QCOM_SCM_STD_FNID(s, c)  (0x42000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))
#define QCOM_SCM_FAST_FNID(s, c) (0xC2000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))

#define QCOM_SCM_FN_PAS_INIT_IMAGE      QCOM_SCM_STD_FNID(0x02u, 0x01u) /* 0x42000201 */
#define QCOM_SCM_FN_PAS_MEM_SETUP       QCOM_SCM_STD_FNID(0x02u, 0x02u) /* 0x42000202 */
#define QCOM_SCM_FN_PAS_AUTH_AND_RESET  QCOM_SCM_STD_FNID(0x02u, 0x05u) /* 0x42000205 */
#define QCOM_SCM_FN_PAS_SHUTDOWN        QCOM_SCM_STD_FNID(0x02u, 0x06u) /* 0x42000206 */
#define QCOM_SCM_FN_MP_ASSIGN           QCOM_SCM_STD_FNID(0x0Cu, 0x16u) /* 0x42000C16 */
#define QCOM_SCM_FN_WAITQ_ACK           QCOM_SCM_STD_FNID(0x24u, 0x01u) /* 0x42002401 */
#define QCOM_SCM_FN_WAITQ_RESUME        QCOM_SCM_STD_FNID(0x24u, 0x02u) /* 0x42002402 */
#define QCOM_SCM_FN_WAITQ_GET_WQ_CTX    QCOM_SCM_FAST_FNID(0x24u, 0x03u) /* 0xC2002403 */

/* 7 args: RO(1), VAL(0), RO(1), VAL(0), RO(1), VAL(0), VAL(0) -> 0x1117 */
#define QCOM_SCM_MP_ASSIGN_ARGINFO      0x1117ULL

#define QCOM_SCM_INTERRUPTED            1
#define QCOM_SCM_WAITQ_SLEEP            2
#define QCOM_SCM_WAITQ_WAKE             3
#define QCOM_SCM_V2_EBUSY               (-12)

#define QCOM_SCM_VMID_HLOS              0x03u
#define QCOM_SCM_VMID_MSS_MSA           0x0Fu
#define QCOM_SCM_VMID_NAV               0x2Bu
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
} MPSS_ELF32_EHDR;

typedef struct {
    ULONG Type;
    ULONG Offset;
    ULONG VAddr;
    ULONG PAddr;
    ULONG FileSz;
    ULONG MemSz;
    ULONG Flags;
    ULONG Align;
} MPSS_ELF32_PHDR;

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
} MPSS_HW_MAP;

static volatile LONG gMpssBusy = 0;
static volatile LONG gMpssBooted = 0;
static volatile LONG gDsmAssigned = 0;
static volatile LONG64 gWokenWqMask = 0;

/* Persistent 4 MiB RMTFS shared memory allocated once (<4GB, MmNonCached). */
static PUCHAR gRmtfsBuf = NULL;
static ULONGLONG gRmtfsPhys = 0;
static ULONG gRmtfsAssigned = 0;
static ULONG gRmtfsVmCount = 0;
static KSPIN_LOCK gRmtfsLock;
static BOOLEAN gRmtfsLockInit = FALSE;

static VOID EnsureRmtfsLock(VOID) {
    if (!gRmtfsLockInit) {
        KeInitializeSpinLock(&gRmtfsLock);
        gRmtfsLockInit = TRUE;
    }
}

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

    DECLARE_CONST_UNICODE_STRING(path, L"\\??\\C:\\ProgramData\\Dada\\Modem\\mpss-boot-trace.txt");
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
    dm_u32 *interrupted_count)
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

static BOOLEAN PollWaitqReady(ULONG target_wq, ULONG max_polls, dm_u32 *interrupted_count) {
    const LONG64 bit = (LONG64)(1ULL << (target_wq & 63u));
    for (ULONG poll = 0; poll < max_polls; poll++) {
        if ((InterlockedOr64(&gWokenWqMask, 0) & bit) != 0) {
            if ((InterlockedAnd64(&gWokenWqMask, ~bit) & bit) != 0) {
                return TRUE;
            }
        }
        for (ULONG drain = 0; drain < 16u; drain++) {
            QCOM_SMC_RES wq_res;
            RtlZeroMemory(&wq_res, sizeof(wq_res));
            SmcDoQuirkLoop(QCOM_SCM_FN_WAITQ_GET_WQ_CTX, 0, 0, 0, 0, 0, &wq_res, interrupted_count);
            if ((LONG)wq_res.a0 != 0) break;
            ULONG woken_wq = (ULONG)wq_res.a1;
            ULONG more = (ULONG)wq_res.a3;
            InterlockedOr64(&gWokenWqMask, (LONG64)(1ULL << (woken_wq & 63u)));
            if (!more) break;
        }
        if ((InterlockedOr64(&gWokenWqMask, 0) & bit) != 0) {
            if ((InterlockedAnd64(&gWokenWqMask, ~bit) & bit) != 0) {
                return TRUE;
            }
        }
        PasSleepMs(1);
    }
    return FALSE;
}

NTSTATUS DadaScmCall4Ex(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG *res_a0,
    ULONGLONG *res_a1,
    ULONGLONG *res_a2,
    ULONGLONG *res_a3,
    ULONG *wq_sleeps_out,
    ULONG *wq_timeouts_out,
    ULONG *last_wq_ctx_out)
{
    ULONG wq_sleeps = 0;
    ULONG wq_timeouts = 0;
    ULONG last_wq_ctx = 0;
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
            SmcDoQuirkLoop(cur_fn, cur_info, c0, c1, c2, c3, &res, NULL);
            if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP && (LONG)res.a0 != QCOM_SCM_WAITQ_WAKE) break;

            BOOLEAN is_wake = ((LONG)res.a0 == QCOM_SCM_WAITQ_WAKE);
            ULONG wq_ctx = (ULONG)res.a1;
            ULONG smc_call_ctx = (ULONG)res.a2;
            last_wq_ctx = wq_ctx;
            if (!is_wake) {
                wq_sleeps++;
                if (!PollWaitqReady(wq_ctx, 500u, NULL)) {
                    wq_timeouts++;
                    PasSleepMs(2);
                }
            }
            cur_fn = is_wake ? QCOM_SCM_FN_WAITQ_ACK : QCOM_SCM_FN_WAITQ_RESUME;
            cur_info = 1ULL;
            c0 = smc_call_ctx;
            c1 = 0;
            c2 = 0;
            c3 = 0;
            if (!is_wake && wq_timeouts >= 2u) break;
        }

        if (res_a0) *res_a0 = res.a0;
        if (res_a1) *res_a1 = res.a1;
        if (res_a2) *res_a2 = res.a2;
        if (res_a3) *res_a3 = res.a3;
        if (wq_sleeps_out) *wq_sleeps_out = wq_sleeps;
        if (wq_timeouts_out) *wq_timeouts_out = wq_timeouts;
        if (last_wq_ctx_out) *last_wq_ctx_out = last_wq_ctx;

        if ((LONG)res.a0 == QCOM_SCM_V2_EBUSY) {
            PasSleepMs(30);
            continue;
        }
        final_st = ((LONG)res.a0 != 0) ? STATUS_UNSUCCESSFUL : STATUS_SUCCESS;
        PlatformLockRelease(&pil_guard);
        return final_st;
    }
    if (wq_sleeps_out) *wq_sleeps_out = wq_sleeps;
    if (wq_timeouts_out) *wq_timeouts_out = wq_timeouts;
    if (last_wq_ctx_out) *last_wq_ctx_out = last_wq_ctx;
    PlatformLockRelease(&pil_guard);
    return final_st;
}

NTSTATUS DadaScmCall4(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG *res_a0,
    ULONGLONG *res_a1,
    ULONGLONG *res_a2,
    ULONGLONG *res_a3)
{
    return DadaScmCall4Ex(fn_id, arginfo, arg0, arg1, arg2, arg3,
                          res_a0, res_a1, res_a2, res_a3,
                          NULL, NULL, NULL);
}

static NTSTATUS QcomScmCall4(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    DADA_MODEM_BOOT_REPLY *reply)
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
                if (!PollWaitqReady(wq_ctx, 3000u, reply ? &reply->InterruptedRetries : NULL)) {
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
            reply->ScmRet = (dm_i32)res.a0;
            reply->ScmRes0 = res.a1;
            reply->ScmRes1 = res.a2;
            reply->ScmRes2 = res.a3;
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

/*
 * HYP_MEM_PROTECT_ASSIGN (0x42000C16, 7 args):
 * Mirrors sun-qcom_scm.c qcom_scm_assign_mem() + sun-qcom_scm-smc.c extended args:
 *   x2 = mem_to_map_phys, x3 = 16, x4 = src_phys, x5 = ext_phys
 *   ext[0..3] = { src_sz, dest_phys, dest_sz, 0 }
 */
static NTSTATUS QcomScmAssignMem(
    ULONGLONG mem_phys,
    ULONGLONG mem_size,
    const ULONG *src_vmids,
    ULONG src_count,
    const QCOM_SCM_DST_VM_PERM *dst_vms,
    ULONG dst_count,
    DADA_MODEM_BOOT_REPLY *reply)
{
    if (!src_count || src_count > 4u || !dst_count || dst_count > 4u) {
        return STATUS_INVALID_PARAMETER;
    }
    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR page = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, low, high, boundary, MmNonCached);
    if (!page) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(page, PAGE_SIZE);

    ULONGLONG page_phys = (ULONGLONG)MmGetPhysicalAddress(page).QuadPart;
    ULONG src_sz = src_count * sizeof(ULONG);
    ULONG map_sz = sizeof(QCOM_SCM_MEM_MAP_INFO);
    ULONG dst_sz = dst_count * sizeof(QCOM_SCM_DST_VM_PERM);

    /* 64-byte aligned sub-buffers matching sun-qcom_scm.c layout */
    ULONG off_src = 0x000u;
    ULONG off_map = 0x040u;
    ULONG off_dst = 0x080u;
    ULONG off_ext = 0x100u;

    RtlCopyMemory(page + off_src, src_vmids, src_sz);

    QCOM_SCM_MEM_MAP_INFO *map_info = (QCOM_SCM_MEM_MAP_INFO *)(page + off_map);
    map_info->MemAddr = mem_phys;
    map_info->MemSize = mem_size;

    RtlCopyMemory(page + off_dst, dst_vms, dst_sz);

    ULONGLONG *ext = (ULONGLONG *)(page + off_ext);
    ext[0] = (ULONGLONG)src_sz;
    ext[1] = page_phys + off_dst;
    ext[2] = (ULONGLONG)dst_sz;
    ext[3] = 0ULL;
    KeMemoryBarrier();

    NTSTATUS st = QcomScmCall4(
        QCOM_SCM_FN_MP_ASSIGN,
        QCOM_SCM_MP_ASSIGN_ARGINFO,
        page_phys + off_map,
        (ULONGLONG)map_sz,
        page_phys + off_src,
        page_phys + off_ext,
        reply);
    if (NT_SUCCESS(st) && reply && reply->ScmRes0 != 0) {
        st = STATUS_UNSUCCESSFUL;
    }

    MmFreeContiguousMemorySpecifyCache(page, PAGE_SIZE, MmNonCached);
    return st;
}

static NTSTATUS EnsureRmtfsSharedMemory(DADA_MODEM_BOOT_REPLY *reply) {
    EnsureRmtfsLock();
    if (gRmtfsBuf && gRmtfsAssigned) return STATUS_SUCCESS;

    if (!gRmtfsBuf) {
        PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
        PUCHAR buf = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(MPSS_RMTFS_SIZE, low, high, boundary, MmNonCached);
        if (!buf) return STATUS_INSUFFICIENT_RESOURCES;
        RtlZeroMemory(buf, MPSS_RMTFS_SIZE);
        KeMemoryBarrier();
        gRmtfsBuf = buf;
        gRmtfsPhys = (ULONGLONG)MmGetPhysicalAddress(buf).QuadPart;
    }

    const ULONG src_vm[1] = { QCOM_SCM_VMID_HLOS };
    QCOM_SCM_DST_VM_PERM dst3[3];
    RtlZeroMemory(dst3, sizeof(dst3));
    dst3[0].Vmid = QCOM_SCM_VMID_HLOS;    dst3[0].Perm = QCOM_SCM_PERM_RW;
    dst3[1].Vmid = QCOM_SCM_VMID_MSS_MSA; dst3[1].Perm = QCOM_SCM_PERM_RW;
    dst3[2].Vmid = QCOM_SCM_VMID_NAV;     dst3[2].Perm = QCOM_SCM_PERM_RW;

    TraceStep("before_RMTFS_assign3", 6u, (ULONG)gRmtfsPhys, MPSS_RMTFS_SIZE, 0);
    NTSTATUS st = QcomScmAssignMem(gRmtfsPhys, MPSS_RMTFS_SIZE, src_vm, 1u, dst3, 3u, reply);
    TraceStep("after_RMTFS_assign3", 6u, (ULONG)gRmtfsPhys, reply ? reply->ScmRes0 : 0, (LONG)st);
    if (NT_SUCCESS(st)) {
        gRmtfsAssigned = 1u;
        gRmtfsVmCount = 3u;
        return STATUS_SUCCESS;
    }

    /* Fallback to 2-VM {HLOS, MSS_MSA} if NAV VMID is not enabled on this firmware. */
    TraceStep("before_RMTFS_assign2", 7u, (ULONG)gRmtfsPhys, MPSS_RMTFS_SIZE, 0);
    st = QcomScmAssignMem(gRmtfsPhys, MPSS_RMTFS_SIZE, src_vm, 1u, dst3, 2u, reply);
    TraceStep("after_RMTFS_assign2", 7u, (ULONG)gRmtfsPhys, reply ? reply->ScmRes0 : 0, (LONG)st);
    if (NT_SUCCESS(st)) {
        gRmtfsAssigned = 1u;
        gRmtfsVmCount = 2u;
    }
    return st;
}

static NTSTATUS AssignDsmPartitions(DADA_MODEM_BOOT_REPLY *reply) {
    if (InterlockedCompareExchange(&gDsmAssigned, 0, 0) != 0) return STATUS_SUCCESS;

    const ULONG src_vm[1] = { QCOM_SCM_VMID_HLOS };
    QCOM_SCM_DST_VM_PERM dst[1];
    RtlZeroMemory(dst, sizeof(dst));
    dst[0].Vmid = QCOM_SCM_VMID_MSS_MSA;
    dst[0].Perm = QCOM_SCM_PERM_RW;

    TraceStep("before_DSM1_assign", 8u, (ULONG)MPSS_DSM1_PHYS, MPSS_DSM1_SIZE, 0);
    NTSTATUS st = QcomScmAssignMem(MPSS_DSM1_PHYS, MPSS_DSM1_SIZE, src_vm, 1u, dst, 1u, reply);
    TraceStep("after_DSM1_assign", 8u, (ULONG)MPSS_DSM1_PHYS, reply ? reply->ScmRes0 : 0, (LONG)st);
    if (!NT_SUCCESS(st)) return st;

    TraceStep("before_DSM2_assign", 9u, (ULONG)MPSS_DSM2_PHYS, MPSS_DSM2_SIZE, 0);
    st = QcomScmAssignMem(MPSS_DSM2_PHYS, MPSS_DSM2_SIZE, src_vm, 1u, dst, 1u, reply);
    TraceStep("after_DSM2_assign", 9u, (ULONG)MPSS_DSM2_PHYS, reply ? reply->ScmRes0 : 0, (LONG)st);
    if (!NT_SUCCESS(st)) {
        /* Best-effort rollback of DSM1 back to HLOS. */
        const ULONG rb_src[1] = { QCOM_SCM_VMID_MSS_MSA };
        QCOM_SCM_DST_VM_PERM rb_dst[1];
        RtlZeroMemory(rb_dst, sizeof(rb_dst));
        rb_dst[0].Vmid = QCOM_SCM_VMID_HLOS;
        rb_dst[0].Perm = QCOM_SCM_PERM_RW;
        (VOID)QcomScmAssignMem(MPSS_DSM1_PHYS, MPSS_DSM1_SIZE, rb_src, 1u, rb_dst, 1u, NULL);
        return st;
    }

    InterlockedExchange(&gDsmAssigned, 1);
    return STATUS_SUCCESS;
}

static VOID UnassignDsmPartitions(DADA_MODEM_BOOT_REPLY *reply) {
    if (InterlockedCompareExchange(&gDsmAssigned, 0, 0) == 0) return;

    const ULONG src_vm[1] = { QCOM_SCM_VMID_MSS_MSA };
    QCOM_SCM_DST_VM_PERM dst[1];
    RtlZeroMemory(dst, sizeof(dst));
    dst[0].Vmid = QCOM_SCM_VMID_HLOS;
    dst[0].Perm = QCOM_SCM_PERM_RW;

    (VOID)QcomScmAssignMem(MPSS_DSM1_PHYS, MPSS_DSM1_SIZE, src_vm, 1u, dst, 1u, reply);
    (VOID)QcomScmAssignMem(MPSS_DSM2_PHYS, MPSS_DSM2_SIZE, src_vm, 1u, dst, 1u, reply);
    InterlockedExchange(&gDsmAssigned, 0);
}

/* Cmd-DB / RPMh / QMP power & interconnect helpers (mirrors adsp_pas.c) */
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

static NTSTATUS RpmhXferSingle(MPSS_HW_MAP *hw, ULONG address, ULONG *value, BOOLEAN write) {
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

static NTSTATUS RpmhWriteSingle(MPSS_HW_MAP *hw, ULONG address, ULONG value) {
    return RpmhXferSingle(hw, address, &value, TRUE);
}

static NTSTATUS RpmhReadSingle(MPSS_HW_MAP *hw, ULONG address, ULONG *value_out) {
    ULONG v = 0;
    NTSTATUS st = RpmhXferSingle(hw, address, &v, FALSE);
    if (NT_SUCCESS(st) && value_out) *value_out = v;
    return st;
}

static NTSTATUS VoteArcRail(MPSS_HW_MAP *hw, const CHAR *name) {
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

static NTSTATUS QmpSendMessage(MPSS_HW_MAP *hw, const CHAR *msg) {
    PLATFORM_LOCK_GUARD guard = { 0 };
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

static NTSTATUS QmpSendModemLoadState(MPSS_HW_MAP *hw, BOOLEAN on) {
    return QmpSendMessage(hw, on
        ? "{class: image, res: load_state, name: modem, val: on}"
        : "{class: image, res: load_state, name: modem, val: off}");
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

    const ULONG chunk_cap = 0x40000u; /* 256 KiB scratch chunk */
    PUCHAR scratch = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, min(expected_size, chunk_cap), 'MdaD');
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

    ExFreePoolWithTag(scratch, 'MdaD');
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
    DADA_MODEM_BOOT_REPLY *reply)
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
    if (mdt_fsize < sizeof(MPSS_ELF32_EHDR) || mdt_fsize > 0x40000u) {
        ZwClose(h_mdt);
        return STATUS_DATA_ERROR;
    }

    ULONG mdt_size = (ULONG)mdt_fsize;
    PUCHAR mdt = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, mdt_size, 'MdaD');
    if (!mdt) {
        ZwClose(h_mdt);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    st = ZwReadFile(h_mdt, NULL, NULL, NULL, &iosb, mdt, mdt_size, NULL, NULL);
    ZwClose(h_mdt);
    if (!NT_SUCCESS(st) || iosb.Information != mdt_size) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return NT_SUCCESS(st) ? STATUS_DATA_ERROR : st;
    }

    ULONG crc = Crc32Compute(mdt, mdt_size);
    if (pas_id == MPSS_DTB_PAS_ID) reply->DtbCrc32 = crc;
    else reply->ModemCrc32 = crc;

    const MPSS_ELF32_EHDR *ehdr = (const MPSS_ELF32_EHDR *)mdt;
    if (*(const ULONG *)ehdr->Ident != 0x464C457Fu || ehdr->Ident[4] != 1u || ehdr->Ident[5] != 1u ||
        (ehdr->PhOff & 3u) != 0 || ehdr->PhEntSize != sizeof(MPSS_ELF32_PHDR) || ehdr->PhNum < 2u ||
        (ULONGLONG)ehdr->PhOff + (ULONGLONG)ehdr->PhNum * sizeof(MPSS_ELF32_PHDR) > mdt_size) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return STATUS_DATA_ERROR;
    }

    const MPSS_ELF32_PHDR *phdrs = (const MPSS_ELF32_PHDR *)(mdt + ehdr->PhOff);
    ULONG hash_idx = 0;
    for (ULONG i = 1; i < ehdr->PhNum; i++) {
        if ((phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH) {
            hash_idx = i;
            break;
        }
    }
    if (phdrs[0].Type == ELF_PT_LOAD || hash_idx == 0 ||
        phdrs[0].FileSz < ehdr->PhOff + (ULONG)ehdr->PhNum * sizeof(MPSS_ELF32_PHDR)) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return STATUS_DATA_ERROR;
    }

    ULONG ehdr_size = phdrs[0].FileSz;
    ULONG hash_size = phdrs[hash_idx].FileSz;
    ULONG meta_size = ehdr_size + hash_size;
    if (ehdr_size > mdt_size || meta_size == 0 || meta_size > 0x40000u) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return STATUS_DATA_ERROR;
    }

    BOOLEAN is_split = FALSE;
    for (ULONG i = 0; i < ehdr->PhNum; i++) {
        if (!phdrs[i].FileSz) continue;
        if ((ULONGLONG)phdrs[i].Offset + phdrs[i].FileSz > mdt_size) {
            is_split = TRUE;
            break;
        }
    }

    ULONGLONG min_addr = MAXULONGLONG, max_addr = 0;
    BOOLEAN relocate = FALSE;
    for (ULONG i = 0; i < ehdr->PhNum; i++) {
        if (phdrs[i].Type != ELF_PT_LOAD || (phdrs[i].Flags & MDT_TYPE_MASK) == MDT_TYPE_HASH || phdrs[i].MemSz == 0) {
            continue;
        }
        if (phdrs[i].FileSz > phdrs[i].MemSz || (phdrs[i].PAddr & 3u) != 0) {
            ExFreePoolWithTag(mdt, 'MdaD');
            return STATUS_DATA_ERROR;
        }
        if (phdrs[i].Flags & MDT_RELOCATABLE) relocate = TRUE;
        if (phdrs[i].PAddr < min_addr) min_addr = phdrs[i].PAddr;
        ULONGLONG seg_end = ((ULONGLONG)phdrs[i].PAddr + phdrs[i].MemSz + 0xFFFu) & ~0xFFFULL;
        if (seg_end > max_addr) max_addr = seg_end;
    }
    ULONGLONG reloc = relocate ? min_addr : mem_phys;
    if (max_addr <= min_addr || (max_addr - reloc) > mem_size) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return STATUS_BUFFER_OVERFLOW;
    }

    ULONG meta_alloc = (meta_size + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFULL }, boundary = { .QuadPart = 0 };
    PUCHAR meta_buf = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(meta_alloc, low, high, boundary, MmNonCached);
    if (!meta_buf) {
        ExFreePoolWithTag(mdt, 'MdaD');
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(meta_buf, meta_alloc);
    RtlCopyMemory(meta_buf, mdt, ehdr_size);
    if (meta_size == mdt_size) {
        RtlCopyMemory(meta_buf + ehdr_size, mdt + ehdr_size, hash_size);
    } else if ((ULONGLONG)phdrs[hash_idx].Offset + hash_size <= mdt_size) {
        RtlCopyMemory(meta_buf + ehdr_size, mdt + phdrs[hash_idx].Offset, hash_size);
    } else {
        st = StreamSegmentToMapped(dir_prefix, stem, hash_idx, meta_buf + ehdr_size, hash_size);
        if (!NT_SUCCESS(st)) goto out;
    }
    KeMemoryBarrier();
    PHYSICAL_ADDRESS meta_phys = MmGetPhysicalAddress(meta_buf);

    /* 1. PAS_INIT_IMAGE (0x42000201) */
    reply->Step = base_step + 1u;
    TraceStep("before_PAS_INIT", reply->Step, pas_id, (ULONGLONG)meta_phys.QuadPart, 0);
    st = QcomScmCall4(QCOM_SCM_FN_PAS_INIT_IMAGE, 0x82ULL, pas_id, (ULONGLONG)meta_phys.QuadPart, 0, 0, reply);
    TraceStep("after_PAS_INIT", reply->Step, pas_id, reply->ScmRes0, reply->ScmRet);
    if (!NT_SUCCESS(st)) goto out;

    /* 2. PAS_MEM_SETUP (0x42000202) */
    if (relocate) {
        reply->Step = base_step + 2u;
        TraceStep("before_PAS_MEM_SETUP", reply->Step, pas_id, mem_phys, 0);
        st = QcomScmCall4(QCOM_SCM_FN_PAS_MEM_SETUP, 0x03ULL, pas_id, mem_phys, max_addr - min_addr, 0, reply);
        TraceStep("after_PAS_MEM_SETUP", reply->Step, pas_id, max_addr - min_addr, reply->ScmRet);
        if (!NT_SUCCESS(st)) goto out;
    }

    /* 3. Load segments into WC mapping and unmap BEFORE PAS_AUTH_AND_RESET */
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
            if (!is_split && (ULONGLONG)phdrs[i].Offset + phdrs[i].FileSz <= mdt_size) {
                RtlCopyMemory(mapped + off, mdt + phdrs[i].Offset, phdrs[i].FileSz);
            } else {
                st = StreamSegmentToMapped(dir_prefix, stem, i, mapped + off, phdrs[i].FileSz);
                if (!NT_SUCCESS(st)) break;
            }
        }
        if (phdrs[i].MemSz > phdrs[i].FileSz) {
            RtlZeroMemory(mapped + off + phdrs[i].FileSz, phdrs[i].MemSz - phdrs[i].FileSz);
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(mapped, mem_size);
    TraceStep("after_segments", reply->Step, pas_id, mem_phys, (LONG)st);
    if (!NT_SUCCESS(st)) goto out;

    /* 4. PAS_AUTH_AND_RESET (0x42000205) */
    reply->Step = base_step + 4u;
    TraceStep("before_PAS_AUTH_RESET", reply->Step, pas_id, 0, 0);
    st = QcomScmCall4(QCOM_SCM_FN_PAS_AUTH_AND_RESET, 0x01ULL, pas_id, 0, 0, 0, reply);
    TraceStep("after_PAS_AUTH_RESET", reply->Step, pas_id, reply->ScmRes0, reply->ScmRet);

out:
    if (NT_SUCCESS(st)) {
        *retained_meta = meta_buf;
        *retained_meta_size = meta_alloc;
    } else {
        MmFreeContiguousMemorySpecifyCache(meta_buf, meta_alloc, MmNonCached);
    }
    ExFreePoolWithTag(mdt, 'MdaD');
    return st;
}

NTSTATUS DadaMpssBootFromWindows(DADA_MODEM_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->Step = 1u;
        reply->NtStatus = (dm_i32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }
    if (DadaModemTransportIsAlive() && InterlockedCompareExchange(&gMpssBooted, 0, 0) != 0) {
        reply->Step = 100u;
        reply->NtStatus = (dm_i32)STATUS_SUCCESS;
        reply->DsmAssigned = (dm_u32)InterlockedCompareExchange(&gDsmAssigned, 0, 0);
        reply->RmtfsAssigned = gRmtfsAssigned;
        reply->RmtfsPhys = gRmtfsPhys;
        reply->RmtfsSize = gRmtfsBuf ? MPSS_RMTFS_SIZE : 0u;
        reply->GlinkVersionReady = 1u;
        return STATUS_SUCCESS;
    }
    if (InterlockedCompareExchange(&gMpssBusy, 1, 0) != 0) {
        reply->Step = 2u;
        reply->NtStatus = (dm_i32)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    /* Search order: external (C:\ProgramData\Dada\Modem\ro\firmware) -> DadaFirmware (%13%\modem\ro\firmware) -> own %13%\ro\firmware. */
    WCHAR fw_dir[DADA_PKG_DIR_MAX_CHARS];
    WCHAR pkg_fw_dir[DADA_PKG_DIR_MAX_CHARS];
    const WCHAR *kDirs[4];
    ULONG kDirCount = 0u;
    kDirs[kDirCount++] = L"\\??\\C:\\ProgramData\\Dada\\Modem\\ro\\firmware";
    kDirs[kDirCount++] = L"\\??\\C:\\ProgramData\\Dada\\Modem\\firmware";
    if (DadaFwDirBuildPath(L"modem\\ro\\firmware", fw_dir, RTL_NUMBER_OF(fw_dir))) {
        kDirs[kDirCount++] = fw_dir;
    }
    if (DadaPkgDirBuildPath(L"ro\\firmware", pkg_fw_dir, RTL_NUMBER_OF(pkg_fw_dir))) {
        kDirs[kDirCount++] = pkg_fw_dir;
    }
    const WCHAR *chosen_dir = NULL;
    for (ULONG i = 0; i < kDirCount; i++) {
        HANDLE h = NULL;
        ULONGLONG sz = 0;
        if (NT_SUCCESS(OpenFirmwareFile(kDirs[i], L"modem.mdt", &h, &sz))) {
            ZwClose(h);
            if (NT_SUCCESS(OpenFirmwareFile(kDirs[i], L"modem_dtb.mdt", &h, &sz))) {
                ZwClose(h);
                chosen_dir = kDirs[i];
                break;
            }
        }
    }
    if (!chosen_dir) {
        InterlockedExchange(&gMpssBusy, 0);
        reply->Step = 3u;
        reply->NtStatus = (dm_i32)STATUS_OBJECT_NAME_NOT_FOUND;
        return STATUS_OBJECT_NAME_NOT_FOUND;
    }

    typedef struct {
        const CHAR *Name;
        ULONG Addr;
        ULONG Orig;
        BOOLEAN Saved;
        BOOLEAN Voted;
        BOOLEAN DropToZero;
        BOOLEAN RelaxFloor;
    } MPSS_PROXY_SLOT;
    MPSS_PROXY_SLOT arc_slots[5] = {
        { "xo.lvl",  0, 0, FALSE, FALSE, FALSE, FALSE },
        { "cx.lvl",  0, 0, FALSE, FALSE, FALSE, FALSE },
        { "mss.lvl", 0, 0, FALSE, FALSE, TRUE,  FALSE }, /* Dedicated Modem rail: always unvote to 0 */
        { "mx.lvl",  0, 0, FALSE, FALSE, FALSE, FALSE },
        { "mxc.lvl", 0, 0, FALSE, FALSE, FALSE, FALSE },
    };
    MPSS_PROXY_SLOT bcm_slots[8];
    RtlZeroMemory(bcm_slots, sizeof(bcm_slots));
    PUCHAR dtb_meta = NULL, modem_meta = NULL;
    ULONG dtb_meta_sz = 0, modem_meta_sz = 0;
    PLATFORM_LOCK_GUARD gpu_boot_guard;
    RtlZeroMemory(&gpu_boot_guard, sizeof(gpu_boot_guard));
    BOOLEAN gpu_boot_locked = FALSE;
    BOOLEAN bcm_boosted = FALSE;

    MPSS_HW_MAP hw;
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

    /* Guard against re-entering PAS segment copies while TZ still owns MPSS/DTB carveouts. */
    if (InterlockedCompareExchange(&gMpssBooted, 0, 0) != 0) {
        DADA_MODEM_BOOT_REPLY shut_rep;
        RtlZeroMemory(&shut_rep, sizeof(shut_rep));
        NTSTATUS sst = QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, MPSS_PAS_ID, 0, 0, 0, &shut_rep);
        (VOID)QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, MPSS_DTB_PAS_ID, 0, 0, 0, NULL);
        TraceStep("reinit_PAS_SHUTDOWN", 4u, (ULONG)shut_rep.ScmRet, shut_rep.ScmRes0, (LONG)sst);
        InterlockedExchange(&gMpssBooted, 0);
    }

    /* Serialize only against Adreno's one-time initial Start(); no runtime GPU pause is needed. */
    if (NT_SUCCESS(PlatformGpuMpssBootLockAcquire(&gpu_boot_guard))) {
        gpu_boot_locked = TRUE;
    }

    /* 1. Ensure 4 MiB RMTFS shared memory is allocated & assigned before MPSS boots */
    reply->Step = 5u;
    st = EnsureRmtfsSharedMemory(reply);
    reply->RmtfsAssigned = gRmtfsAssigned;
    reply->RmtfsPhys = gRmtfsPhys;
    reply->RmtfsSize = gRmtfsBuf ? MPSS_RMTFS_SIZE : 0u;
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 2. Assign DSM1 (0x84A00000) & DSM2 (0x89300000) to MSS_MSA per sun_mpss_resource */
    reply->Step = 8u;
    st = AssignDsmPartitions(reply);
    reply->DsmAssigned = (dm_u32)InterlockedCompareExchange(&gDsmAssigned, 0, 0);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 3. Notify AOSS QMP load_state = modem on */
    reply->Step = 10u;
    TraceStep("before_QMP_load_state", reply->Step, 0, 0, 0);
    st = QmpSendModemLoadState(&hw, TRUE);
    TraceStep("after_QMP_load_state", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 4. Vote RPMh ARC rails xo.lvl + cx.lvl + mss.lvl (+ mx.lvl/mxc.lvl) per live.dtb remoteproc-mss.
     *    Save pre-boot APPS DRV votes for shared rails so cleanup drops MAX-TURBO proxy votes
     *    after MPSS handover (mss.lvl -> 0, shared rails -> pre-boot floor). */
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
              ((arc_slots[3].Orig & 0xFFu) << 16) | ((arc_slots[4].Orig & 0xFFu) << 24),
              ((arc_slots[0].Saved ? 1u : 0u) | (arc_slots[1].Saved ? 2u : 0u) |
               (arc_slots[3].Saved ? 8u : 0u) | (arc_slots[4].Saved ? 16u : 0u)),
              0);

    reply->Step = 11u;
    NTSTATUS xo_st = VoteArcRail(&hw, "xo.lvl");
    if (NT_SUCCESS(xo_st)) arc_slots[0].Voted = TRUE;
    TraceStep("after_xo", reply->Step, CmdDbAddr(hw.CmdDb, "xo.lvl"), 0, (LONG)xo_st);

    st = VoteArcRail(&hw, "cx.lvl");
    if (NT_SUCCESS(st)) arc_slots[1].Voted = TRUE;
    TraceStep("after_cx", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    reply->Step = 12u;
    st = VoteArcRail(&hw, "mss.lvl");
    if (NT_SUCCESS(st)) arc_slots[2].Voted = TRUE;
    TraceStep("after_mss", reply->Step, 0, 0, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    NTSTATUS mx_st = VoteArcRail(&hw, "mx.lvl");
    if (NT_SUCCESS(mx_st)) arc_slots[3].Voted = TRUE;
    NTSTATUS mxc_st = VoteArcRail(&hw, "mxc.lvl");
    if (NT_SUCCESS(mxc_st)) arc_slots[4].Voted = TRUE;
    TraceStep("after_mx", reply->Step, (ULONG)mx_st, (ULONG)mxc_st, 0);

    /* 5. Vote full SM8750 DDR/NoC BCMs during MPSS cold boot so concurrent Adreno 830
     *    120Hz DMA cannot starve MPSS Hexagon early initialization. Unvoted/relaxed after boot. */
    static const struct { const CHAR *Name; ULONG VoteX; ULONG VoteY; BOOLEAN DropToZero; BOOLEAN RelaxFloor; } kBcmsBoost[] = {
        { "CN0", 1u,      1u,      FALSE, FALSE }, { "SN0", 0x800u,  0x800u,  FALSE, FALSE },
        { "CE0", 0x800u,  0x800u,  TRUE,  FALSE }, { "SN3", 0x800u,  0x800u,  TRUE,  FALSE },
        { "SH1", 1u,      1u,      FALSE, FALSE }, { "SH0", 0x3FFFu, 0x3FFFu, FALSE, TRUE  },
        { "MC0", 0x3FFFu, 0x3FFFu, FALSE, TRUE  }, { "ACV", 0u,      1u,      FALSE, FALSE }
    };
    _Static_assert(RTL_NUMBER_OF(kBcmsBoost) == RTL_NUMBER_OF(bcm_slots), "bcm_slots size");
    reply->Step = 13u;
    ULONG acv_addr = 0, acv_cmd = 0;
    NTSTATUS acv_st = STATUS_NOT_FOUND;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kBcmsBoost); i++) {
        ULONG addr = CmdDbAddr(hw.CmdDb, kBcmsBoost[i].Name);
        bcm_slots[i].Name = kBcmsBoost[i].Name;
        bcm_slots[i].Addr = addr;
        bcm_slots[i].DropToZero = kBcmsBoost[i].DropToZero;
        bcm_slots[i].RelaxFloor = kBcmsBoost[i].RelaxFloor;
        if (!addr) continue; /* Non-fatal if a board Cmd-DB omits an optional BCM */
        if (!kBcmsBoost[i].DropToZero && !kBcmsBoost[i].RelaxFloor) {
            if (NT_SUCCESS(RpmhReadSingle(&hw, addr, &bcm_slots[i].Orig))) {
                bcm_slots[i].Saved = TRUE;
            }
        }
        ULONG cmd = BCM_TCS_CMD(kBcmsBoost[i].VoteX, kBcmsBoost[i].VoteY);
        st = RpmhWriteSingle(&hw, addr, cmd);
        if (NT_SUCCESS(st)) bcm_slots[i].Voted = TRUE;
        if (kBcmsBoost[i].Name[0] == 'A' && kBcmsBoost[i].Name[1] == 'C' && kBcmsBoost[i].Name[2] == 'V') {
            acv_addr = addr;
            acv_cmd = cmd;
            acv_st = st;
        }
        if (!NT_SUCCESS(st)) break;
    }
    if (NT_SUCCESS(st)) bcm_boosted = TRUE;
    TraceStep("after_ACV", reply->Step, acv_addr, acv_cmd, (LONG)acv_st);
    TraceStep("after_BCMs", reply->Step, RTL_NUMBER_OF(kBcmsBoost), 0u, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* Reset stale SMEM GLINK FIFO pointers & SMP2P state (critical after AuxiliaryOS kexec from Android) */
    DadaModemTransportResetForBoot();

    /* 6. Load & authenticate modem_dtb (PAS 0x26 -> 0x9B000000) */
    st = PilLoadAndAuth(chosen_dir, L"modem_dtb", MPSS_DTB_PAS_ID, MPSS_DTB_MEM_PHYS, MPSS_DTB_MEM_SIZE,
                        20u, &dtb_meta, &dtb_meta_sz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 7. Load & authenticate modem (PAS 0x04 -> 0x8BA00000) */
    st = PilLoadAndAuth(chosen_dir, L"modem", MPSS_PAS_ID, MPSS_MEM_PHYS, MPSS_MEM_SIZE,
                        30u, &modem_meta, &modem_meta_sz, reply);
    if (!NT_SUCCESS(st)) goto cleanup;

    InterlockedExchange(&gMpssBooted, 1);
    reply->Step = 40u;
    DadaModemTransportWake();

    /* Wait up to 5 seconds for MPSS GLINK version handshake (not stale SMP2P bits). */
    for (ULONG w = 0; w < 250u; w++) {
        DADA_MODEM_SNAPSHOT chk;
        DadaModemFillSnapshot(&chk);
        if (chk.GlinkVersionReady) break;
        PasSleepMs(20);
    }

    DADA_MODEM_SNAPSHOT snap;
    DadaModemFillSnapshot(&snap);
    reply->Smp2pSlaveBits = snap.Smp2pSlaveBits;
    reply->GlinkVersionReady = snap.GlinkVersionReady;
    TraceStep("MPSS_PAS_COMPLETE", reply->Step, reply->DtbCrc32, reply->ModemCrc32,
              (LONG)((snap.GlinkVersionReady << 16) | (snap.Smp2pSlaveBits & 0xFFFFu)));

    if (!DadaModemTransportIsAlive()) {
        PHYSICAL_ADDRESS dpa;
        dpa.QuadPart = 0x14680000ULL;
        PUCHAR imem = (PUCHAR)MmMapIoSpaceEx(dpa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
        if (imem) {
            ULONG d0 = MmioRd32(imem, 0xC98u);
            ULONG d1 = MmioRd32(imem, 0xC9Cu);
            TraceStep("MPSS_DIAG_IMEM_DSM", 41u, d0, d1, 0);
            MmUnmapIoSpace(imem, PAGE_SIZE);
        }
        dpa.QuadPart = 0x0C3F0000ULL;
        PUCHAR rstat = (PUCHAR)MmMapIoSpaceEx(dpa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
        if (rstat) {
            ULONG s0 = MmioRd32(rstat, 0x00u);
            ULONG s1 = MmioRd32(rstat, 0x04u);
            TraceStep("MPSS_DIAG_RPMH_STAT", 42u, s0, s1, 0);
            MmUnmapIoSpace(rstat, PAGE_SIZE);
        }
    }

cleanup:
    if (hw.CmdDb && hw.Rsc) {
        ULONG unvoted_bcm = 0, unvoted_arc = 0;
        for (ULONG i = 0; i < RTL_NUMBER_OF(bcm_slots); i++) {
            if (!bcm_slots[i].Voted || !bcm_slots[i].Addr) continue;
            if (bcm_slots[i].DropToZero) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, BCM_TCS_UNVOTE))) unvoted_bcm++;
            } else if (bcm_slots[i].RelaxFloor) {
                /* SH0/MC0 are owned dynamically by dada_cpupwr/ddr.c; relax cleanly to Tier 0 (0x80). */
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, BCM_TCS_CMD(0x80u, 0x80u)))) unvoted_bcm++;
            } else if (bcm_slots[i].Saved) {
                ULONG restore = bcm_slots[i].Orig | BCM_TCS_UNVOTE;
                if (NT_SUCCESS(RpmhWriteSingle(&hw, bcm_slots[i].Addr, restore))) unvoted_bcm++;
            }
        }
        /* Release ARC proxy votes in reverse order (mxc -> mx -> mss -> cx -> xo). */
        for (LONG i = (LONG)RTL_NUMBER_OF(arc_slots) - 1; i >= 0; i--) {
            if (!arc_slots[i].Voted || !arc_slots[i].Addr) continue;
            if (arc_slots[i].DropToZero) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, arc_slots[i].Addr, 0u))) unvoted_arc++;
            } else if (arc_slots[i].Saved) {
                if (NT_SUCCESS(RpmhWriteSingle(&hw, arc_slots[i].Addr, arc_slots[i].Orig))) unvoted_arc++;
            }
        }
        if (bcm_boosted || unvoted_arc || unvoted_bcm) {
            TraceStep("after_proxy_unvote", 43u, unvoted_arc, unvoted_bcm, 0);
        }
    }
    if (gpu_boot_locked) {
        PlatformLockRelease(&gpu_boot_guard);
    }
    if (modem_meta) MmFreeContiguousMemorySpecifyCache(modem_meta, modem_meta_sz, MmNonCached);
    if (dtb_meta) MmFreeContiguousMemorySpecifyCache(dtb_meta, dtb_meta_sz, MmNonCached);
    if (hw.Ipcc) MmUnmapIoSpace(hw.Ipcc, PAGE_SIZE);
    if (hw.Qmp) MmUnmapIoSpace(hw.Qmp, QMP_MAP_SIZE);
    if (hw.Rsc) MmUnmapIoSpace(hw.Rsc, RSC_SIZE);
    if (hw.CmdDb) MmUnmapIoSpace(hw.CmdDb, CMD_DB_SIZE);
    reply->NtStatus = (dm_i32)st;
    InterlockedExchange(&gMpssBusy, 0);
    return st;
}

NTSTATUS DadaMpssShutdownFromWindows(DADA_MODEM_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->NtStatus = (dm_i32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }
    if (InterlockedCompareExchange(&gMpssBusy, 1, 0) != 0) {
        reply->NtStatus = (dm_i32)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    reply->Step = 90u;
    NTSTATUS st = QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, MPSS_PAS_ID, 0, 0, 0, reply);
    if (NT_SUCCESS(st)) {
        (VOID)QcomScmCall4(QCOM_SCM_FN_PAS_SHUTDOWN, 0x01ULL, MPSS_DTB_PAS_ID, 0, 0, 0, NULL);
        UnassignDsmPartitions(NULL);
        InterlockedExchange(&gMpssBooted, 0);
    }
    reply->DsmAssigned = (dm_u32)InterlockedCompareExchange(&gDsmAssigned, 0, 0);
    reply->RmtfsAssigned = gRmtfsAssigned;
    reply->RmtfsPhys = gRmtfsPhys;
    reply->RmtfsSize = gRmtfsBuf ? MPSS_RMTFS_SIZE : 0u;
    reply->NtStatus = (dm_i32)st;
    InterlockedExchange(&gMpssBusy, 0);
    return st;
}

VOID DadaMpssGetRmtfsInfo(DADA_MODEM_RMTFS_INFO *info) {
    RtlZeroMemory(info, sizeof(*info));
    info->Size = sizeof(*info);
    info->Assigned = gRmtfsAssigned;
    info->PhysAddr = gRmtfsPhys;
    info->BufferSize = gRmtfsBuf ? MPSS_RMTFS_SIZE : 0u;
    info->VmCount = gRmtfsVmCount;
}

BOOLEAN DadaMpssIsBooted(VOID) {
    return InterlockedCompareExchange(&gMpssBooted, 0, 0) != 0;
}

BOOLEAN DadaMpssIsDsmAssigned(VOID) {
    return InterlockedCompareExchange(&gDsmAssigned, 0, 0) != 0;
}

NTSTATUS DadaMpssRmtfsRead(ULONG offset, UCHAR *dst, ULONG len) {
    if (!gRmtfsBuf || !gRmtfsAssigned) return STATUS_DEVICE_NOT_READY;
    if (!dst || len == 0 || len > DADA_MODEM_MAX_RMTFS_IO || offset > MPSS_RMTFS_SIZE || len > MPSS_RMTFS_SIZE - offset) {
        return STATUS_INVALID_PARAMETER;
    }
    EnsureRmtfsLock();
    KIRQL irql;
    KeAcquireSpinLock(&gRmtfsLock, &irql);
    KeMemoryBarrier();
    RtlCopyMemory(dst, gRmtfsBuf + offset, len);
    KeReleaseSpinLock(&gRmtfsLock, irql);
    return STATUS_SUCCESS;
}

NTSTATUS DadaMpssRmtfsWrite(ULONG offset, const UCHAR *src, ULONG len) {
    if (!gRmtfsBuf || !gRmtfsAssigned) return STATUS_DEVICE_NOT_READY;
    if (!src || len == 0 || len > DADA_MODEM_MAX_RMTFS_IO || offset > MPSS_RMTFS_SIZE || len > MPSS_RMTFS_SIZE - offset) {
        return STATUS_INVALID_PARAMETER;
    }
    EnsureRmtfsLock();
    KIRQL irql;
    KeAcquireSpinLock(&gRmtfsLock, &irql);
    RtlCopyMemory(gRmtfsBuf + offset, src, len);
    KeMemoryBarrier();
    KeReleaseSpinLock(&gRmtfsLock, irql);
    return STATUS_SUCCESS;
}

VOID DadaMpssCleanup(VOID) {
    /* Keep RMTFS physical buffer intact if already assigned to MSS_MSA so TZ page tables
     * never point to freed Windows RAM. Only free if never assigned to remote VM. */
    if (gRmtfsBuf && !gRmtfsAssigned) {
        MmFreeContiguousMemorySpecifyCache(gRmtfsBuf, MPSS_RMTFS_SIZE, MmNonCached);
        gRmtfsBuf = NULL;
        gRmtfsPhys = 0;
    }
}

NTSTATUS DadaPasVoteIpaPower(BOOLEAN enable, ULONG *ip0_vote_out) {
    if (ip0_vote_out) *ip0_vote_out = 0u;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_LEVEL;

    MPSS_HW_MAP hw;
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
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }

    /* 1. Vote RPMh IPA core clock BCM "IP0" to 120 MHz (or 0 when disabling).
     * Mirrors clk-rpmh.c: unit = le32(aux->unit) * 1000 Hz; vote = rate / unit. */
    ULONG ip0_addr = CmdDbAddr(hw.CmdDb, "IP0");
    if (!ip0_addr) {
        st = STATUS_NOT_FOUND;
        goto cleanup;
    }
    ULONG vote = 0u;
    if (enable) {
        ULONG unit_khz = (ULONG)CmdDbAuxWord(hw.CmdDb, "IP0", 0u) |
                         ((ULONG)CmdDbAuxWord(hw.CmdDb, "IP0", 1u) << 16);
        if (unit_khz == 0u) unit_khz = 1000u;
        ULONGLONG hz = (ULONGLONG)unit_khz * 1000ULL;
        vote = (ULONG)(120000000ULL / hz);
        if (vote == 0u) vote = 1u;
        if (vote > 0x3FFFu) vote = 0x3FFFu;
    }
    if (ip0_vote_out) *ip0_vote_out = vote;
    ULONG tcs_data = enable ? BCM_TCS_CMD(0u, vote) : (1u << 30); /* commit=1, valid=0 */
    st = RpmhWriteSingle(&hw, ip0_addr, tcs_data);
    TraceStep("IPA_BCM_IP0", 50u, ip0_addr, tcs_data, (LONG)st);
    if (!NT_SUCCESS(st)) goto cleanup;

    /* 2. Vote SM8750 memory/config interconnect BCMs for IPA DMA & register path. */
    if (enable) {
        static const struct { const CHAR *Name; ULONG Val; } kIpaBcms[] = {
            { "CN0", 1u }, { "SN0", 0x80u }, { "SH0", 0x80u }, { "MC0", 0x80u }
        };
        for (ULONG i = 0; i < RTL_NUMBER_OF(kIpaBcms); i++) {
            ULONG addr = CmdDbAddr(hw.CmdDb, kIpaBcms[i].Name);
            if (!addr) continue;
            (VOID)RpmhWriteSingle(&hw, addr, BCM_TCS_CMD(kIpaBcms[i].Val, kIpaBcms[i].Val));
        }
    }

    /* 3. AOSS QMP retention control: val=0 disables IPA power collapse while active. */
    st = QmpSendMessage(&hw, enable
        ? "{class: bcm, res: ipa_pc, val: 0}"
        : "{class: bcm, res: ipa_pc, val: 1}");
    TraceStep("IPA_QMP_PC", 51u, enable ? 0u : 1u, 0u, (LONG)st);
    if (enable) {
        PasSleepMs(5);
    }

cleanup:
    if (hw.Ipcc) MmUnmapIoSpace(hw.Ipcc, PAGE_SIZE);
    if (hw.Qmp) MmUnmapIoSpace(hw.Qmp, QMP_MAP_SIZE);
    if (hw.Rsc) MmUnmapIoSpace(hw.Rsc, RSC_SIZE);
    if (hw.CmdDb) MmUnmapIoSpace(hw.CmdDb, CMD_DB_SIZE);
    return st;
}

NTSTATUS DadaPasBootIpaFws(DADA_MODEM_BOOT_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        reply->NtStatus = (dm_i32)STATUS_INVALID_LEVEL;
        return STATUS_INVALID_LEVEL;
    }

    /* Search order: external (C:\ProgramData\Dada\Modem\ro\firmware) -> DadaFirmware (%13%\modem\ro\firmware) -> own %13%\ro\firmware. */
    WCHAR fw_dir[DADA_PKG_DIR_MAX_CHARS];
    WCHAR pkg_fw_dir[DADA_PKG_DIR_MAX_CHARS];
    const WCHAR *kDirs[4];
    ULONG kDirCount = 0u;
    kDirs[kDirCount++] = L"\\??\\C:\\ProgramData\\Dada\\Modem\\ro\\firmware";
    kDirs[kDirCount++] = L"\\??\\C:\\ProgramData\\Dada\\Modem\\firmware";
    if (DadaFwDirBuildPath(L"modem\\ro\\firmware", fw_dir, RTL_NUMBER_OF(fw_dir))) {
        kDirs[kDirCount++] = fw_dir;
    }
    if (DadaPkgDirBuildPath(L"ro\\firmware", pkg_fw_dir, RTL_NUMBER_OF(pkg_fw_dir))) {
        kDirs[kDirCount++] = pkg_fw_dir;
    }
    const WCHAR *chosen_dir = NULL;
    for (ULONG i = 0; i < kDirCount; i++) {
        HANDLE h = NULL;
        ULONGLONG sz = 0;
        if (NT_SUCCESS(OpenFirmwareFile(kDirs[i], L"ipa_fws.mdt", &h, &sz))) {
            ZwClose(h);
            chosen_dir = kDirs[i];
            break;
        }
    }
    if (!chosen_dir) {
        reply->Step = 60u;
        reply->NtStatus = (dm_i32)STATUS_OBJECT_NAME_NOT_FOUND;
        return STATUS_OBJECT_NAME_NOT_FOUND;
    }

    PUCHAR meta = NULL;
    ULONG meta_sz = 0;
    /* NEVER call PAS_SHUTDOWN(0x0F): stock ipam.ko never shuts down ipa_fws; calling
     * PAS_SHUTDOWN(0x0F) on SM8750 triggers an immediate TZ/SoC hard reset. */
    NTSTATUS st = PilLoadAndAuth(chosen_dir, L"ipa_fws", DADA_IPA_PAS_ID,
                                 DADA_IPA_GSI_MEM_PHYS, DADA_IPA_GSI_MEM_SIZE,
                                 60u, &meta, &meta_sz, reply);
    if (meta) MmFreeContiguousMemorySpecifyCache(meta, meta_sz, MmNonCached);
    reply->NtStatus = (dm_i32)st;
    return st;
}

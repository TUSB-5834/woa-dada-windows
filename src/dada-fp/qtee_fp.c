/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 EL1 QTEE / SMCINVOKE / SHM Bridge / IMemRegion / CAppLoader
 * (UID 122) / QSEECom_send_cmd (0x0424) / Listener CBO transport for Xiaomi 15
 * (dada, SM8750-AB) fingerprint bringup.
 *
 * Coexistence invariant: NEVER calls QCOM_SCM_FN_QSEOS_DEREG_LISTENER(8192).
 */
#include "dada_fp.h"
#include "../platform/lock.h"

#define QCOM_SCM_STD_FNID(s, c)         (0x42000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))
#define QCOM_SCM_FAST_FNID(s, c)        (0xC2000000ULL | (((ULONGLONG)(s) & 0xFFULL) << 8) | ((ULONGLONG)(c) & 0xFFULL))

#define QCOM_SCM_FN_SHM_BRIDGE_ENABLE   0x42000C1CULL
#define QCOM_SCM_FN_SHM_BRIDGE_DELETE   0x42000C1DULL
#define QCOM_SCM_FN_SHM_BRIDGE_CREATE   0x42000C1EULL
#define QCOM_SCM_FN_SMCINVOKE_CB_RSP    0x72000601ULL
#define QCOM_SCM_FN_SMCINVOKE_INVOKE    0x72000602ULL
#define QCOM_SCM_FN_WAITQ_ACK           QCOM_SCM_STD_FNID(0x24u, 0x01u)
#define QCOM_SCM_FN_WAITQ_RESUME        QCOM_SCM_STD_FNID(0x24u, 0x02u)
#define QCOM_SCM_FN_WAITQ_GET_WQ_CTX    QCOM_SCM_FAST_FNID(0x24u, 0x03u)

#define QCOM_SCM_ARGINFO_SHM_CREATE     0x0004ULL
#define QCOM_SCM_ARGINFO_SHM_DELETE     0x0001ULL
#define QCOM_SCM_ARGINFO_SMCINVOKE      0x0224ULL
#define QCOM_SCM_ARGINFO_CB_RSP         0x0022ULL

#define QCOM_SCM_INTERRUPTED            1
#define QCOM_SCM_WAITQ_SLEEP            2
#define QCOM_SCM_WAITQ_WAKE             3
#define QCOM_SCM_V2_EBUSY               (-12)

#define QCOM_SCM_VMID_HLOS              0x03ULL
#define QCOM_SCM_PERM_RW                0x06ULL
#define QCOM_SHM_BRIDGE_NUM_VM_SHIFT    9u
#define SHMBRIDGE_RESULT_NOTSUPP        4

#define QTEE_OBJ_NULL                   0u
#define QTEE_OBJ_ROOT                   1u
#define QTEE_OBJ_NS_BIT                 0x80000000u
#define QTEE_OBJ_PRIMORDIAL             QTEE_OBJ_NS_BIT
#define QTEE_OBJ_OP_MASK                0xFFFFu
#define QTEE_OBJ_OP_RETAIN              0xFFFEu
#define QTEE_OBJ_OP_RELEASE             0xFFFFu

#define QTEE_ROOT_OP_REG_WITH_CRED      5u
#define QTEE_CLIENT_ENV_OP_OPEN         0u
#define QTEE_FEATURE_VER_UID            2033u
#define QTEE_FEATURE_VER_OP_GET         0u
#define QTEE_FEATURE_VER_QTEE_ID        10u
#define QTEE_APP_LOADER_UID             122u /* CAppLoader */
#define QTEE_APP_LOADER_OP_LOAD_BUF     0u   /* counts = 0x1101 */
#define QTEE_APP_LOADER_OP_LOOKUP_TA    2u   /* counts = 0x1011 */
#define QTEE_QSEECOM_SEND_CMD_OP        0u   /* counts = 0x0424 */

#define QTEE_PRIM_OP_MAP_REGION         0u
#define QTEE_PRIM_OP_YIELD              1u
#define QTEE_PRIM_OP_SLEEP              2u

#define QTEE_LISTENER_OP_REQUEST        0u
#define QTEE_LISTENER_OP_WAIT           1u

#define QTEE_RESULT_INBOUND_REQ_NEEDED  3ULL

#define QTEE_MSG_OK                     0u
#define QTEE_MSG_ERROR                  1u
#define QTEE_MSG_ERROR_INVALID          2u
#define QTEE_MSG_ERROR_UNAVAIL          ((ULONG)-96)
#define QTEE_MSG_ERROR_TIMEOUT          ((ULONG)-103)

#define QTEE_INBUF_SIZE                 (192u * PAGE_SIZE) /* 768 KiB */
#define QTEE_OUTBUF_SIZE                (96u * PAGE_SIZE)  /* 384 KiB */
#define QTEE_MAX_SHM_SIZE               (20u * 1024u * 1024u) /* 20 MiB for fingerpr_da (~12.4 MiB) */
#define QTEE_MAX_MEM_SLOTS              16u
#define QTEE_MAX_MAP_REFS               32u
#define QTEE_MAX_LISTENERS              8u
#define QTEE_MAX_PENDING_CBS            8u
#define QTEE_POOL_TAG                   'pFqD'

#pragma pack(push, 1)
typedef union {
    struct {
        df_u32 Offset;
        df_u32 Size;
    } b;
    df_u32 Obj;
} FP_QTEE_MSG_ARG;

typedef struct {
    df_u32 Cxt;
    df_u32 Op;
    df_u32 Counts;
    FP_QTEE_MSG_ARG Args[1];
} FP_QTEE_MSG_INVOKE;

typedef struct {
    df_u32 Result;
    df_u32 Cxt;
    df_u32 Op;
    df_u32 Counts;
    FP_QTEE_MSG_ARG Args[1];
} FP_QTEE_MSG_CALLBACK;

typedef struct {
    df_u64 Paddr;
    df_u64 Len;
    df_u32 Perms;
} FP_QTEE_MAPPING_INFO;
#pragma pack(pop)

C_ASSERT(sizeof(FP_QTEE_MSG_ARG) == 8);
C_ASSERT(FIELD_OFFSET(FP_QTEE_MSG_INVOKE, Args) == 12);
C_ASSERT(FIELD_OFFSET(FP_QTEE_MSG_CALLBACK, Args) == 16);
C_ASSERT(sizeof(FP_QTEE_MAPPING_INFO) == 20);

typedef struct {
    ULONGLONG a0, a1, a2, a3, a6;
} FP_SMC_RES;

typedef struct {
    PUCHAR    Vaddr;
    ULONGLONG Paddr;
    ULONG     Size;
    ULONGLONG ShmHandle;
    BOOLEAN   ShmBridged;
} FP_QTEE_DMA_BUF;

typedef struct {
    BOOLEAN         Used;
    ULONG           MemObjId;
    LONG            RefCount;
    BOOLEAN         IsListener;
    FP_QTEE_DMA_BUF Dma;
} FP_QTEE_MEM_SLOT;

typedef struct {
    BOOLEAN Used;
    ULONG   MapObjId;
    ULONG   MemSlotIdx;
    LONG    RefCount;
} FP_QTEE_MAP_REF;

typedef struct {
    BOOLEAN Used;
    BOOLEAN Registered;
    ULONG   ListenerId;
    ULONG   CboObjId;
    ULONG   MemObjId;
    ULONG   MemSlotIdx;
} FP_QTEE_LISTENER_SLOT;

typedef struct {
    BOOLEAN Used;
    BOOLEAN Dispatched;
    BOOLEAN Completed;
    ULONG   CbId;
    ULONG   ListenerId;
    ULONG   ShmSlot;
    ULONG   Op;
    ULONG   ShmSize;
    LONG    QteeResult;
    KEVENT  DoneEvent;
} FP_QTEE_PENDING_CB;

typedef struct {
    volatile LONG         LockInit;
    KSPIN_LOCK            Lock;
    KMUTEX                InvokeMutex;
    KEVENT                CbAvailEvent;
    BOOLEAN               Ready;
    BOOLEAN               ShmBridgeEnabled;
    LONG                  ShmBridgeEnableRet;
    LONG                  ShmBridgeCreateRet;
    ULONG                 ClientEnvId;
    ULONG                 AppLoaderId;
    ULONG                 AppObjId;
    ULONG                 TaMemObjId;
    ULONG                 TaMemSlot;
    ULONG                 AuxAppObjId;
    ULONG                 AuxTaMemObjId;
    ULONG                 AuxTaMemSlot;
    ULONG                 KmAppObjId;
    ULONG                 KmSvcObjId;
    ULONG                 RegObjId;
    ULONG                 QteeVersion;
    ULONG                 NextLocalObjId;
    ULONG                 NextCbId;
    ULONG                 CbTraceCount;
    ULONG                 CbTraceHead;
    DADA_FP_CB_TRACE      CbTraces[DADA_FP_CB_TRACE_CAP];
    FP_QTEE_DMA_BUF       InBuf;
    FP_QTEE_DMA_BUF       OutBuf;
    FP_QTEE_MEM_SLOT      MemSlots[QTEE_MAX_MEM_SLOTS];
    FP_QTEE_MAP_REF       MapRefs[QTEE_MAX_MAP_REFS];
    FP_QTEE_LISTENER_SLOT Listeners[QTEE_MAX_LISTENERS];
    FP_QTEE_PENDING_CB    PendingCbs[QTEE_MAX_PENDING_CBS];
} FP_QTEE_CTX;

static FP_QTEE_CTX gFpQtee;
static volatile LONG64 gFpWokenWqMask = 0;

static __forceinline ULONG AlignUp8(ULONG v) {
    return (v + 7u) & ~7u;
}

static __forceinline ULONG AlignUpPage(ULONG v) {
    return (v + (PAGE_SIZE - 1u)) & ~(PAGE_SIZE - 1u);
}

static VOID QteeSleepMs(ULONG Ms) {
    if (Ms == 0u) return;
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)Ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static VOID QteeEnsureLocks(VOID) {
    if (InterlockedCompareExchange(&gFpQtee.LockInit, 1, 0) == 0) {
        KeInitializeSpinLock(&gFpQtee.Lock);
        KeInitializeMutex(&gFpQtee.InvokeMutex, 0);
        KeInitializeEvent(&gFpQtee.CbAvailEvent, NotificationEvent, FALSE);
        gFpQtee.NextLocalObjId = QTEE_OBJ_NS_BIT + 0x00100001u;
        gFpQtee.NextCbId = 1u;
        gFpQtee.TaMemSlot = MAXULONG;
        gFpQtee.AuxTaMemSlot = MAXULONG;
        InterlockedExchange(&gFpQtee.LockInit, 2);
    } else {
        while (InterlockedCompareExchange(&gFpQtee.LockInit, 2, 2) != 2) {
            QteeSleepMs(1u);
        }
    }
}

static __declspec(noinline) VOID FpSmcQuirk(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG quirk_a6,
    FP_SMC_RES *out)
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

static VOID FpSmcQuirkLoop(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    FP_SMC_RES *res)
{
    ULONGLONG cur_fn = fn_id;
    ULONGLONG a6 = 0;
    for (ULONG iter = 0; iter < 500000u; iter++) {
        FpSmcQuirk(cur_fn, arginfo, arg0, arg1, arg2, arg3, a6, res);
        if ((LONG)res->a0 != QCOM_SCM_INTERRUPTED) return;
        cur_fn = res->a0;
        a6 = res->a6;
    }
}

static BOOLEAN FpPollWaitqReady(ULONG target_wq, ULONG max_polls) {
    const LONG64 bit = (LONG64)(1ULL << (target_wq & 63u));
    for (ULONG poll = 0; poll < max_polls; poll++) {
        if ((InterlockedOr64(&gFpWokenWqMask, 0) & bit) != 0) {
            if ((InterlockedAnd64(&gFpWokenWqMask, ~bit) & bit) != 0) return TRUE;
        }
        for (ULONG drain = 0; drain < 16u; drain++) {
            FP_SMC_RES wq_res;
            RtlZeroMemory(&wq_res, sizeof(wq_res));
            FpSmcQuirkLoop(QCOM_SCM_FN_WAITQ_GET_WQ_CTX, 0, 0, 0, 0, 0, &wq_res);
            if ((LONG)wq_res.a0 != 0) break;
            ULONG woken_wq = (ULONG)wq_res.a1;
            ULONG more = (ULONG)wq_res.a3;
            InterlockedOr64(&gFpWokenWqMask, (LONG64)(1ULL << (woken_wq & 63u)));
            if (!more) break;
        }
        if ((InterlockedOr64(&gFpWokenWqMask, 0) & bit) != 0) {
            if ((InterlockedAnd64(&gFpWokenWqMask, ~bit) & bit) != 0) return TRUE;
        }
        QteeSleepMs(1u);
    }
    return FALSE;
}

static NTSTATUS FpScmCall4(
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
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;

    PLATFORM_LOCK_GUARD pil_guard;
    RtlZeroMemory(&pil_guard, sizeof(pil_guard));
    NTSTATUS lock_st = PlatformPilLockAcquire(&pil_guard);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    NTSTATUS final_st = STATUS_DEVICE_BUSY;
    for (ULONG busy_try = 0; busy_try <= 20u; busy_try++) {
        ULONGLONG cur_fn = fn_id;
        ULONGLONG cur_info = arginfo;
        ULONGLONG c0 = arg0, c1 = arg1, c2 = arg2, c3 = arg3;
        FP_SMC_RES res;
        RtlZeroMemory(&res, sizeof(res));
        ULONG wq_timeouts = 0u;

        for (ULONG wq_try = 0; wq_try < 500u; wq_try++) {
            FpSmcQuirkLoop(cur_fn, cur_info, c0, c1, c2, c3, &res);
            if ((LONG)res.a0 != QCOM_SCM_WAITQ_SLEEP && (LONG)res.a0 != QCOM_SCM_WAITQ_WAKE) break;

            BOOLEAN is_wake = ((LONG)res.a0 == QCOM_SCM_WAITQ_WAKE);
            ULONG wq_ctx = (ULONG)res.a1;
            ULONG smc_call_ctx = (ULONG)res.a2;
            if (!is_wake) {
                if (!FpPollWaitqReady(wq_ctx, 500u)) {
                    wq_timeouts++;
                    QteeSleepMs(2u);
                }
            }
            cur_fn = is_wake ? QCOM_SCM_FN_WAITQ_ACK : QCOM_SCM_FN_WAITQ_RESUME;
            cur_info = 1ULL;
            c0 = smc_call_ctx;
            c1 = 0; c2 = 0; c3 = 0;
            if (!is_wake && wq_timeouts >= 2u) break;
        }

        if (res_a0) *res_a0 = res.a0;
        if (res_a1) *res_a1 = res.a1;
        if (res_a2) *res_a2 = res.a2;
        if (res_a3) *res_a3 = res.a3;

        if ((LONG)res.a0 == QCOM_SCM_V2_EBUSY) {
            QteeSleepMs(30u);
            continue;
        }
        final_st = ((LONG)res.a0 != 0) ? STATUS_UNSUCCESSFUL : STATUS_SUCCESS;
        PlatformLockRelease(&pil_guard);
        return final_st;
    }

    PlatformLockRelease(&pil_guard);
    return final_st;
}

static NTSTATUS QteeAllocDmaBuf(ULONG size, BOOLEAN use_shm_bridge, FP_QTEE_DMA_BUF *out, LONG *bridge_ret_out) {
    RtlZeroMemory(out, sizeof(*out));
    ULONG aligned = AlignUpPage(size);
    if (aligned == 0u || aligned > QTEE_MAX_SHM_SIZE) {
        return STATUS_INVALID_PARAMETER;
    }

    PHYSICAL_ADDRESS low = { .QuadPart = 0 };
    PHYSICAL_ADDRESS high = { .QuadPart = 0xFFFFFFFFULL };
    PHYSICAL_ADDRESS boundary = { .QuadPart = 0 };
    PUCHAR va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(aligned, low, high, boundary, MmNonCached);
    if (!va) {
        high.QuadPart = 0xFFFFFFFFFFFFULL;
        va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(aligned, low, high, boundary, MmNonCached);
    }
    if (!va) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(va, aligned);
    ULONGLONG pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    KeMemoryBarrier();

    out->Vaddr = va;
    out->Paddr = pa;
    out->Size = aligned;

    if (use_shm_bridge) {
        ULONGLONG a0 = 0, a1 = 0, a2 = 0, a3 = 0;
        ULONGLONG pfn_ns = pa | QCOM_SCM_PERM_RW;
        ULONGLONG ipfn_s = pa | QCOM_SCM_PERM_RW;
        ULONGLONG sz_flags = (ULONGLONG)aligned | (1ULL << QCOM_SHM_BRIDGE_NUM_VM_SHIFT);
        NTSTATUS st = FpScmCall4(
            QCOM_SCM_FN_SHM_BRIDGE_CREATE,
            QCOM_SCM_ARGINFO_SHM_CREATE,
            pfn_ns, ipfn_s, sz_flags, QCOM_SCM_VMID_HLOS,
            &a0, &a1, &a2, &a3);
        if (bridge_ret_out) {
            *bridge_ret_out = NT_SUCCESS(st) ? (LONG)a1 : (LONG)a0;
        }
        if (!NT_SUCCESS(st) || a1 != 0ULL) {
            MmFreeContiguousMemorySpecifyCache(va, aligned, MmNonCached);
            RtlZeroMemory(out, sizeof(*out));
            return STATUS_UNSUCCESSFUL;
        }
        out->ShmHandle = a2;
        out->ShmBridged = TRUE;
    }
    return STATUS_SUCCESS;
}

static VOID QteeFreeDmaBuf(FP_QTEE_DMA_BUF *buf) {
    if (!buf || !buf->Vaddr) return;
    if (buf->ShmBridged) {
        ULONGLONG a0 = 0, a1 = 0, a2 = 0, a3 = 0;
        (VOID)FpScmCall4(
            QCOM_SCM_FN_SHM_BRIDGE_DELETE,
            QCOM_SCM_ARGINFO_SHM_DELETE,
            buf->ShmHandle, 0, 0, 0,
            &a0, &a1, &a2, &a3);
    }
    MmFreeContiguousMemorySpecifyCache(buf->Vaddr, buf->Size, MmNonCached);
    RtlZeroMemory(buf, sizeof(*buf));
}

static NTSTATUS QteeAllocMemSlot(ULONG size, BOOLEAN is_listener, ULONG *slot_out, ULONG *mem_obj_out) {
    FP_QTEE_DMA_BUF dma;
    LONG bret = 0;
    NTSTATUS st = QteeAllocDmaBuf(size, gFpQtee.ShmBridgeEnabled, &dma, &bret);
    if (!NT_SUCCESS(st)) return st;

    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    ULONG slot = QTEE_MAX_MEM_SLOTS;
    for (ULONG i = 0; i < QTEE_MAX_MEM_SLOTS; i++) {
        if (!gFpQtee.MemSlots[i].Used) {
            slot = i;
            gFpQtee.MemSlots[i].Used = TRUE;
            gFpQtee.MemSlots[i].MemObjId = gFpQtee.NextLocalObjId++;
            gFpQtee.MemSlots[i].RefCount = 1;
            gFpQtee.MemSlots[i].IsListener = is_listener;
            gFpQtee.MemSlots[i].Dma = dma;
            if (slot_out) *slot_out = i;
            if (mem_obj_out) *mem_obj_out = gFpQtee.MemSlots[i].MemObjId;
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    if (slot == QTEE_MAX_MEM_SLOTS) {
        QteeFreeDmaBuf(&dma);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DadaFpQteeFreeMemObj(ULONG MemObjId) {
    QteeEnsureLocks();
    FP_QTEE_DMA_BUF to_free;
    RtlZeroMemory(&to_free, sizeof(to_free));
    BOOLEAN found = FALSE;

    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_MEM_SLOTS; i++) {
        if (gFpQtee.MemSlots[i].Used && gFpQtee.MemSlots[i].MemObjId == MemObjId) {
            to_free = gFpQtee.MemSlots[i].Dma;
            RtlZeroMemory(&gFpQtee.MemSlots[i], sizeof(gFpQtee.MemSlots[i]));
            for (ULONG m = 0; m < QTEE_MAX_MAP_REFS; m++) {
                if (gFpQtee.MapRefs[m].Used && gFpQtee.MapRefs[m].MemSlotIdx == i) {
                    RtlZeroMemory(&gFpQtee.MapRefs[m], sizeof(gFpQtee.MapRefs[m]));
                }
            }
            found = TRUE;
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    if (!found) return STATUS_NOT_FOUND;
    QteeFreeDmaBuf(&to_free);
    return STATUS_SUCCESS;
}

static VOID RecordCbTrace(ULONG cxt, ULONG op, ULONG counts, ULONG lid, ULONG cmd_id, LONG result) {
    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    ULONG idx = gFpQtee.CbTraceHead % DADA_FP_CB_TRACE_CAP;
    gFpQtee.CbTraces[idx].Cxt = cxt;
    gFpQtee.CbTraces[idx].Op = op;
    gFpQtee.CbTraces[idx].Counts = counts;
    gFpQtee.CbTraces[idx].ListenerId = lid;
    gFpQtee.CbTraces[idx].CmdId = cmd_id;
    gFpQtee.CbTraces[idx].Result = result;
    gFpQtee.CbTraceHead++;
    if (gFpQtee.CbTraceCount < DADA_FP_CB_TRACE_CAP) {
        gFpQtee.CbTraceCount++;
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
}

static BOOLEAN QteeFindListenerByCbo(ULONG cbo_id, ULONG *slot_out, ULONG *lid_out, ULONG *mem_slot_out, ULONG *shm_size_out) {
    KIRQL irql;
    BOOLEAN found = FALSE;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_LISTENERS; i++) {
        if (gFpQtee.Listeners[i].Used && gFpQtee.Listeners[i].CboObjId == cbo_id) {
            ULONG mslot = gFpQtee.Listeners[i].MemSlotIdx;
            if (slot_out) *slot_out = i;
            if (lid_out) *lid_out = gFpQtee.Listeners[i].ListenerId;
            if (mem_slot_out) *mem_slot_out = mslot;
            if (shm_size_out) *shm_size_out = (mslot < QTEE_MAX_MEM_SLOTS) ? gFpQtee.MemSlots[mslot].Dma.Size : 0u;
            found = TRUE;
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
    return found;
}

static LONG QteeDispatchUserListenerCb(ULONG slot, ULONG listener_id, ULONG op, ULONG shm_size) {
    KIRQL irql;
    FP_QTEE_PENDING_CB *cb = NULL;
    ULONG cb_id = 0;

    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_PENDING_CBS; i++) {
        if (!gFpQtee.PendingCbs[i].Used) {
            cb = &gFpQtee.PendingCbs[i];
            cb->Used = TRUE;
            cb->Dispatched = FALSE;
            cb->Completed = FALSE;
            cb->CbId = gFpQtee.NextCbId++;
            if (cb->CbId == 0u) cb->CbId = gFpQtee.NextCbId++;
            cb->ListenerId = listener_id;
            cb->ShmSlot = slot;
            cb->Op = op;
            cb->ShmSize = shm_size;
            cb->QteeResult = (LONG)QTEE_MSG_ERROR;
            KeInitializeEvent(&cb->DoneEvent, NotificationEvent, FALSE);
            cb_id = cb->CbId;
            KeSetEvent(&gFpQtee.CbAvailEvent, IO_NO_INCREMENT, FALSE);
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    if (!cb) return (LONG)QTEE_MSG_ERROR_UNAVAIL;

    LARGE_INTEGER timeout;
    timeout.QuadPart = -150000000LL; /* 15 seconds */
    NTSTATUS wst = KeWaitForSingleObject(&cb->DoneEvent, Executive, KernelMode, FALSE, &timeout);

    LONG res = (LONG)QTEE_MSG_ERROR_TIMEOUT;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    if (cb->Used && cb->CbId == cb_id) {
        if (wst == STATUS_SUCCESS && cb->Completed) {
            res = cb->QteeResult;
        }
        cb->Used = FALSE;
        cb->Dispatched = FALSE;
        cb->Completed = FALSE;
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
    return res;
}

static VOID QteeHandleCallback(PUCHAR out_buf, ULONG out_size) {
    FP_QTEE_MSG_CALLBACK *cb = (FP_QTEE_MSG_CALLBACK *)out_buf;
    ULONG cxt = cb->Cxt;
    ULONG op = cb->Op & QTEE_OBJ_OP_MASK;
    ULONG counts = cb->Counts;
    ULONG n_ib = counts & 0xFu;
    ULONG n_ob = (counts >> 4) & 0xFu;
    ULONG n_io = (counts >> 8) & 0xFu;
    ULONG n_oo = (counts >> 12) & 0xFu;
    ULONG n_total = n_ib + n_ob + n_io + n_oo;

    if (FIELD_OFFSET(FP_QTEE_MSG_CALLBACK, Args) + n_total * sizeof(FP_QTEE_MSG_ARG) > out_size) {
        cb->Result = QTEE_MSG_ERROR_INVALID;
        RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, (LONG)cb->Result);
        return;
    }

    if (op == QTEE_OBJ_OP_RETAIN || op == QTEE_OBJ_OP_RELEASE) {
        KIRQL irql;
        KeAcquireSpinLock(&gFpQtee.Lock, &irql);
        for (ULONG m = 0; m < QTEE_MAX_MAP_REFS; m++) {
            if (gFpQtee.MapRefs[m].Used && gFpQtee.MapRefs[m].MapObjId == cxt) {
                if (op == QTEE_OBJ_OP_RETAIN) {
                    gFpQtee.MapRefs[m].RefCount++;
                } else {
                    gFpQtee.MapRefs[m].RefCount--;
                    if (gFpQtee.MapRefs[m].RefCount <= 0) {
                        gFpQtee.MapRefs[m].Used = FALSE;
                    }
                }
                break;
            }
        }
        for (ULONG s = 0; s < QTEE_MAX_MEM_SLOTS; s++) {
            if (gFpQtee.MemSlots[s].Used && gFpQtee.MemSlots[s].MemObjId == cxt) {
                if (op == QTEE_OBJ_OP_RETAIN) {
                    gFpQtee.MemSlots[s].RefCount++;
                } else if (gFpQtee.MemSlots[s].RefCount > 1) {
                    /* Host owns slot lifetime; never free DMA inside TZ callback */
                    gFpQtee.MemSlots[s].RefCount--;
                }
                break;
            }
        }
        KeReleaseSpinLock(&gFpQtee.Lock, irql);
        cb->Result = QTEE_MSG_OK;
        RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, 0);
        return;
    }

    if (cxt == QTEE_OBJ_PRIMORDIAL) {
        if (op == QTEE_PRIM_OP_YIELD) {
            LARGE_INTEGER zero;
            zero.QuadPart = 0;
            KeDelayExecutionThread(KernelMode, FALSE, &zero);
            cb->Result = QTEE_MSG_OK;
            RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, 0);
            return;
        }
        if (op == QTEE_PRIM_OP_SLEEP) {
            if (n_ib == 1u &&
                cb->Args[0].b.Size >= sizeof(ULONG) &&
                cb->Args[0].b.Offset + sizeof(ULONG) <= out_size) {
                ULONG ms = *(ULONG *)(out_buf + cb->Args[0].b.Offset);
                if (ms > 5000u) ms = 5000u;
                QteeSleepMs(ms);
                cb->Result = QTEE_MSG_OK;
            } else {
                cb->Result = QTEE_MSG_ERROR_INVALID;
            }
            RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, (LONG)cb->Result);
            return;
        }
        if (op == QTEE_PRIM_OP_MAP_REGION) {
            if (n_ib == 0u && n_ob == 1u && n_io == 1u && n_oo == 1u &&
                cb->Args[0].b.Size >= sizeof(FP_QTEE_MAPPING_INFO) &&
                cb->Args[0].b.Offset + sizeof(FP_QTEE_MAPPING_INFO) <= out_size) {
                ULONG mem_id = cb->Args[1].Obj;
                ULONGLONG pa = 0;
                ULONG sz = 0;
                ULONG map_id = 0;
                BOOLEAN ok = FALSE;

                KIRQL irql;
                KeAcquireSpinLock(&gFpQtee.Lock, &irql);
                for (ULONG s = 0; s < QTEE_MAX_MEM_SLOTS; s++) {
                    if (gFpQtee.MemSlots[s].Used && gFpQtee.MemSlots[s].MemObjId == mem_id) {
                        for (ULONG m = 0; m < QTEE_MAX_MAP_REFS; m++) {
                            if (!gFpQtee.MapRefs[m].Used) {
                                map_id = gFpQtee.NextLocalObjId++;
                                gFpQtee.MapRefs[m].Used = TRUE;
                                gFpQtee.MapRefs[m].MapObjId = map_id;
                                gFpQtee.MapRefs[m].MemSlotIdx = s;
                                gFpQtee.MapRefs[m].RefCount = 1;
                                pa = gFpQtee.MemSlots[s].Dma.Paddr;
                                sz = gFpQtee.MemSlots[s].Dma.Size;
                                ok = TRUE;
                                break;
                            }
                        }
                        break;
                    }
                }
                KeReleaseSpinLock(&gFpQtee.Lock, irql);

                if (ok) {
                    FP_QTEE_MAPPING_INFO *mi = (FP_QTEE_MAPPING_INFO *)(out_buf + cb->Args[0].b.Offset);
                    mi->Paddr = pa;
                    mi->Len = sz;
                    mi->Perms = (df_u32)QCOM_SCM_PERM_RW;
                    cb->Args[0].b.Size = sizeof(FP_QTEE_MAPPING_INFO);
                    cb->Args[2].Obj = map_id;
                    cb->Result = QTEE_MSG_OK;
                    RecordCbTrace(cxt, cb->Op, counts, 0u, mem_id, 0);
                    return;
                }
            }
            cb->Result = QTEE_MSG_ERROR_INVALID;
            RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, (LONG)cb->Result);
            return;
        }
        cb->Result = QTEE_MSG_ERROR_INVALID;
        RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, (LONG)cb->Result);
        return;
    }

    ULONG slot = 0, lid = 0, mslot = 0, shm_size = 0;
    if (QteeFindListenerByCbo(cxt, &slot, &lid, &mslot, &shm_size)) {
        if (op == QTEE_LISTENER_OP_WAIT) {
            QteeSleepMs(1u);
            cb->Result = QTEE_MSG_OK;
            RecordCbTrace(cxt, cb->Op, counts, lid, 0u, 0);
            return;
        }
        if (op == QTEE_LISTENER_OP_REQUEST) {
            ULONG cmd_id = 0u;
            if (mslot < QTEE_MAX_MEM_SLOTS && gFpQtee.MemSlots[mslot].Used &&
                gFpQtee.MemSlots[mslot].Dma.Vaddr && gFpQtee.MemSlots[mslot].Dma.Size >= 4u) {
                cmd_id = *(ULONG *)gFpQtee.MemSlots[mslot].Dma.Vaddr;
            }
            if (n_ob >= 1u) cb->Args[n_ib + 0u].b.Size = 0u;
            if (n_ob >= 2u &&
                cb->Args[n_ib + 1u].b.Size >= sizeof(ULONG) &&
                cb->Args[n_ib + 1u].b.Offset + sizeof(ULONG) <= out_size) {
                *(ULONG *)(out_buf + cb->Args[n_ib + 1u].b.Offset) = 0u;
                cb->Args[n_ib + 1u].b.Size = sizeof(ULONG);
            }
            for (ULONG i = 0; i < n_oo; i++) {
                cb->Args[n_ib + n_ob + n_io + i].Obj = QTEE_OBJ_NULL;
            }
            LONG res = QteeDispatchUserListenerCb(slot, lid, op, shm_size);
            cb->Result = (df_u32)res;
            RecordCbTrace(cxt, cb->Op, counts, lid, cmd_id, res);
            return;
        }
        cb->Result = QTEE_MSG_ERROR_INVALID;
        RecordCbTrace(cxt, cb->Op, counts, lid, 0u, (LONG)cb->Result);
        return;
    }

    cb->Result = QTEE_MSG_ERROR_UNAVAIL;
    if (cxt > QTEE_OBJ_NS_BIT && cxt < (QTEE_OBJ_NS_BIT + 0x00100000u) &&
        (op == QTEE_LISTENER_OP_REQUEST || op == QTEE_LISTENER_OP_WAIT) &&
        KeGetCurrentIrql() == PASSIVE_LEVEL) {
        if (op == QTEE_LISTENER_OP_REQUEST) {
            if (n_ob >= 1u) cb->Args[n_ib + 0u].b.Size = 0u;
            if (n_ob >= 2u &&
                cb->Args[n_ib + 1u].b.Size >= sizeof(ULONG) &&
                cb->Args[n_ib + 1u].b.Offset + sizeof(ULONG) <= out_size) {
                *(ULONG *)(out_buf + cb->Args[n_ib + 1u].b.Offset) = 0u;
                cb->Args[n_ib + 1u].b.Size = sizeof(ULONG);
            }
            for (ULONG i = 0; i < n_oo; i++) {
                cb->Args[n_ib + n_ob + n_io + i].Obj = QTEE_OBJ_NULL;
            }
        }
        typedef struct {
            df_u32 CboObjId;
            df_u32 Op;
            df_u32 Counts;
            df_u32 Reserved;
        } MODEM_CBO_REQ;
        typedef struct {
            df_i32 NtStatus;
            df_i32 QteeResult;
            df_u32 ListenerId;
            df_u32 Reserved;
        } MODEM_CBO_REP;

        UNICODE_STRING modem_dev_name;
        RtlInitUnicodeString(&modem_dev_name, L"\\Device\\DadaModem");
        PFILE_OBJECT modem_file = NULL;
        PDEVICE_OBJECT modem_dev = NULL;
        NTSTATUS fst = IoGetDeviceObjectPointer(&modem_dev_name, FILE_READ_DATA | FILE_WRITE_DATA,
                                                &modem_file, &modem_dev);
        if (!NT_SUCCESS(fst)) {
            RtlInitUnicodeString(&modem_dev_name, L"\\DosDevices\\DadaModem");
            fst = IoGetDeviceObjectPointer(&modem_dev_name, FILE_READ_DATA | FILE_WRITE_DATA,
                                           &modem_file, &modem_dev);
        }
        if (NT_SUCCESS(fst) && modem_dev && modem_file) {
            MODEM_CBO_REQ mreq;
            MODEM_CBO_REP mrep;
            RtlZeroMemory(&mreq, sizeof(mreq));
            RtlZeroMemory(&mrep, sizeof(mrep));
            mreq.CboObjId = cxt;
            mreq.Op = cb->Op;
            mreq.Counts = counts;

            KEVENT ev;
            IO_STATUS_BLOCK iosb;
            KeInitializeEvent(&ev, NotificationEvent, FALSE);
            RtlZeroMemory(&iosb, sizeof(iosb));
            PIRP irp = IoBuildDeviceIoControlRequest(
                0x80022060u /* DADA_MODEM_QTEE_DISPATCH_CBO_IOCTL */,
                modem_dev,
                &mreq, sizeof(mreq),
                &mrep, sizeof(mrep),
                FALSE,
                &ev,
                &iosb);
            if (irp) {
                NTSTATUS cst = IoCallDriver(modem_dev, irp);
                if (cst == STATUS_PENDING) {
                    KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
                    cst = iosb.Status;
                }
                if (NT_SUCCESS(cst) && mrep.NtStatus == 0) {
                    cb->Result = (df_u32)mrep.QteeResult;
                    ObDereferenceObject(modem_file);
                    RecordCbTrace(cxt, cb->Op, counts, mrep.ListenerId, 0xF0000000u | op, (LONG)cb->Result);
                    return;
                }
                RecordCbTrace(cxt, cb->Op, counts, mrep.ListenerId, 0xE0000000u | ((ULONG)cst & 0xFFFFu), (LONG)mrep.QteeResult);
                ObDereferenceObject(modem_file);
                return;
            }
            ObDereferenceObject(modem_file);
            RecordCbTrace(cxt, cb->Op, counts, 0u, 0xD0000001u, (LONG)cb->Result);
            return;
        }
        RecordCbTrace(cxt, cb->Op, counts, 0u, (ULONG)fst, (LONG)cb->Result);
        return;
    }
    RecordCbTrace(cxt, cb->Op, counts, 0u, 0u, (LONG)cb->Result);
}

typedef struct {
    const UCHAR *Ptr;
    ULONG        Len;
} QTEE_BUF_IN;

typedef struct {
    UCHAR *Ptr;
    ULONG  MaxLen;
    ULONG  ActualLen;
} QTEE_BUF_OUT;

static NTSTATUS QteeInvokeRaw(
    ULONG ObjId,
    ULONG Op,
    ULONG NumIb, const QTEE_BUF_IN *Ib,
    ULONG NumOb, QTEE_BUF_OUT *Ob,
    ULONG NumIo, const ULONG *Io,
    ULONG NumOo, ULONG *Oo,
    LONG *ScmRetOut,
    LONG *QteeResOut)
{
    if (ScmRetOut) *ScmRetOut = 0;
    if (QteeResOut) *QteeResOut = 0;
    if (NumIb > 4u || NumOb > 4u || NumIo > 4u || NumOo > 4u) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG n_total = NumIb + NumOb + NumIo + NumOo;
    ULONG hdr_end = AlignUp8((ULONG)FIELD_OFFSET(FP_QTEE_MSG_INVOKE, Args) + n_total * (ULONG)sizeof(FP_QTEE_MSG_ARG));
    ULONG msg_need = hdr_end;
    for (ULONG i = 0; i < NumIb; i++) {
        ULONG align_len = AlignUp8(Ib[i].Len);
        if (align_len > QTEE_INBUF_SIZE || msg_need > QTEE_INBUF_SIZE - align_len) {
            return STATUS_INVALID_PARAMETER;
        }
        msg_need += align_len;
    }
    for (ULONG i = 0; i < NumOb; i++) {
        ULONG align_len = AlignUp8(Ob[i].MaxLen);
        if (align_len > QTEE_INBUF_SIZE || msg_need > QTEE_INBUF_SIZE - align_len) {
            return STATUS_INVALID_PARAMETER;
        }
        msg_need += align_len;
    }

    KeWaitForSingleObject(&gFpQtee.InvokeMutex, Executive, KernelMode, FALSE, NULL);

    NTSTATUS st = STATUS_SUCCESS;
    LONG b_ret = 0;
    if (!gFpQtee.InBuf.Vaddr) {
        st = QteeAllocDmaBuf(QTEE_INBUF_SIZE, gFpQtee.ShmBridgeEnabled, &gFpQtee.InBuf, &b_ret);
        if (!NT_SUCCESS(st)) {
            if (ScmRetOut) *ScmRetOut = b_ret;
            KeReleaseMutex(&gFpQtee.InvokeMutex, FALSE);
            return st;
        }
    }
    if (!gFpQtee.OutBuf.Vaddr) {
        st = QteeAllocDmaBuf(QTEE_OUTBUF_SIZE, gFpQtee.ShmBridgeEnabled, &gFpQtee.OutBuf, &b_ret);
        if (!NT_SUCCESS(st)) {
            if (ScmRetOut) *ScmRetOut = b_ret;
            KeReleaseMutex(&gFpQtee.InvokeMutex, FALSE);
            return st;
        }
    }

    FP_QTEE_DMA_BUF *in_buf = &gFpQtee.InBuf;
    FP_QTEE_DMA_BUF *out_buf = &gFpQtee.OutBuf;
    RtlZeroMemory(in_buf->Vaddr, msg_need);
    RtlZeroMemory(out_buf->Vaddr, PAGE_SIZE);

    FP_QTEE_MSG_INVOKE *msg = (FP_QTEE_MSG_INVOKE *)in_buf->Vaddr;
    msg->Cxt = ObjId;
    msg->Op = Op;
    msg->Counts = (NumIb & 0xFu) | ((NumOb & 0xFu) << 4) | ((NumIo & 0xFu) << 8) | ((NumOo & 0xFu) << 12);

    ULONG offset = hdr_end;
    ULONG arg_idx = 0;
    for (ULONG i = 0; i < NumIb; i++, arg_idx++) {
        msg->Args[arg_idx].b.Offset = offset;
        msg->Args[arg_idx].b.Size = Ib[i].Len;
        if (Ib[i].Len > 0u && Ib[i].Ptr) {
            RtlCopyMemory(in_buf->Vaddr + offset, Ib[i].Ptr, Ib[i].Len);
        }
        offset += AlignUp8(Ib[i].Len);
    }
    for (ULONG i = 0; i < NumOb; i++, arg_idx++) {
        msg->Args[arg_idx].b.Offset = offset;
        msg->Args[arg_idx].b.Size = Ob[i].MaxLen;
        offset += AlignUp8(Ob[i].MaxLen);
    }
    for (ULONG i = 0; i < NumIo; i++, arg_idx++) {
        msg->Args[arg_idx].Obj = Io[i];
    }
    for (ULONG i = 0; i < NumOo; i++, arg_idx++) {
        msg->Args[arg_idx].Obj = QTEE_OBJ_NULL;
    }
    KeMemoryBarrier();

    BOOLEAN is_cb_rsp = FALSE;
    ULONGLONG a0 = 0, a1 = 0, a2 = 0, a3 = 0;
    /* Cold-boot openFramework reads 8x292KB BGE + all enrolled .QFS templates (~162KB each)
     * in ~16KB listener-10 chunks, easily exceeding 256 callbacks once fingers are enrolled. */
    for (ULONG cb_iter = 0; cb_iter < 16384u; cb_iter++) {
        if (!is_cb_rsp) {
            st = FpScmCall4(
                QCOM_SCM_FN_SMCINVOKE_INVOKE,
                QCOM_SCM_ARGINFO_SMCINVOKE,
                in_buf->Paddr, in_buf->Size,
                out_buf->Paddr, out_buf->Size,
                &a0, &a1, &a2, &a3);
        } else {
            st = FpScmCall4(
                QCOM_SCM_FN_SMCINVOKE_CB_RSP,
                QCOM_SCM_ARGINFO_CB_RSP,
                out_buf->Paddr, out_buf->Size,
                0, 0,
                &a0, &a1, &a2, &a3);
        }
        if (ScmRetOut) *ScmRetOut = (LONG)a0;
        if (QteeResOut) *QteeResOut = (LONG)a2;
        if (!NT_SUCCESS(st)) goto done;
        if (a1 != QTEE_RESULT_INBOUND_REQ_NEEDED) break;

        KeMemoryBarrier();
        QteeHandleCallback(out_buf->Vaddr, out_buf->Size);
        KeMemoryBarrier();
        is_cb_rsp = TRUE;
    }

    if (a1 == QTEE_RESULT_INBOUND_REQ_NEEDED) {
        st = STATUS_IO_TIMEOUT;
        goto done;
    }

    if ((LONG)a2 == 0) {
        for (ULONG i = 0; i < NumOb; i++) {
            ULONG ret_off = msg->Args[NumIb + i].b.Offset;
            ULONG ret_sz = msg->Args[NumIb + i].b.Size;
            if (ret_sz > Ob[i].MaxLen) ret_sz = Ob[i].MaxLen;
            if (ret_off <= in_buf->Size && ret_sz <= in_buf->Size - ret_off) {
                if (ret_sz > 0u && Ob[i].Ptr) {
                    RtlCopyMemory(Ob[i].Ptr, in_buf->Vaddr + ret_off, ret_sz);
                }
                Ob[i].ActualLen = ret_sz;
            }
        }
        ULONG oo_base = NumIb + NumOb + NumIo;
        for (ULONG i = 0; i < NumOo; i++) {
            if (Oo) Oo[i] = msg->Args[oo_base + i].Obj;
        }
    }
    st = STATUS_SUCCESS;

done:
    KeReleaseMutex(&gFpQtee.InvokeMutex, FALSE);
    return st;
}

NTSTATUS DadaFpQteeInit(DADA_FP_QTEE_INFO *InfoOut) {
    QteeEnsureLocks();
    if (!InfoOut) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(InfoOut, sizeof(*InfoOut));
    InfoOut->Size = sizeof(*InfoOut);

    if (gFpQtee.Ready) {
        InfoOut->Ready = 1u;
        InfoOut->ShmBridgeEnabled = gFpQtee.ShmBridgeEnabled ? 1u : 0u;
        InfoOut->ClientEnvId = gFpQtee.ClientEnvId;
        InfoOut->AppLoaderId = gFpQtee.AppLoaderId;
        InfoOut->QteeVersion = gFpQtee.QteeVersion;
        return STATUS_SUCCESS;
    }

    ULONGLONG a0 = 0, a1 = 0, a2 = 0, a3 = 0;
    NTSTATUS st = FpScmCall4(QCOM_SCM_FN_SHM_BRIDGE_ENABLE, 0, 0, 0, 0, 0, &a0, &a1, &a2, &a3);
    gFpQtee.ShmBridgeEnableRet = NT_SUCCESS(st) ? (LONG)a1 : (LONG)a0;
    gFpQtee.ShmBridgeCreateRet = -1;
    gFpQtee.ShmBridgeEnabled = FALSE;

    if (gFpQtee.ShmBridgeEnableRet != SHMBRIDGE_RESULT_NOTSUPP) {
        FP_QTEE_DMA_BUF test_buf;
        LONG cret = 0;
        NTSTATUS cst = QteeAllocDmaBuf(PAGE_SIZE, TRUE, &test_buf, &cret);
        gFpQtee.ShmBridgeCreateRet = cret;
        if (NT_SUCCESS(cst)) {
            gFpQtee.ShmBridgeEnabled = TRUE;
            QteeFreeDmaBuf(&test_buf);
        }
    }

    /* NOTE: NEVER call QCOM_SCM_FN_QSEOS_DEREG_LISTENER(8192) (coexistence with dada_modem). */
    LONG scm_ret = 0, qtee_res = 0;
    ULONG io_null[1] = { QTEE_OBJ_NULL };
    ULONG oo_env[1] = { QTEE_OBJ_NULL };
    st = QteeInvokeRaw(QTEE_OBJ_ROOT, QTEE_ROOT_OP_REG_WITH_CRED,
                       0u, NULL, 0u, NULL, 1u, io_null, 1u, oo_env,
                       &scm_ret, &qtee_res);
    InfoOut->NtStatus = (df_i32)st;
    InfoOut->ScmRet = (df_i32)scm_ret;
    InfoOut->QteeResult = (df_i32)qtee_res;
    if (!NT_SUCCESS(st) || qtee_res != 0 || oo_env[0] == QTEE_OBJ_NULL) {
        return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
    }
    gFpQtee.ClientEnvId = oo_env[0];

    /* Optional version query (UID 2033) */
    df_u32 uid_ver = QTEE_FEATURE_VER_UID;
    QTEE_BUF_IN ib_ver = { (const UCHAR *)&uid_ver, sizeof(uid_ver) };
    ULONG oo_feat[1] = { QTEE_OBJ_NULL };
    if (NT_SUCCESS(QteeInvokeRaw(gFpQtee.ClientEnvId, QTEE_CLIENT_ENV_OP_OPEN,
                                 1u, &ib_ver, 0u, NULL, 0u, NULL, 1u, oo_feat,
                                 &scm_ret, &qtee_res)) &&
        qtee_res == 0 && oo_feat[0] != QTEE_OBJ_NULL) {
        df_u32 qid = QTEE_FEATURE_VER_QTEE_ID;
        df_u32 qver = 0;
        QTEE_BUF_IN ib_q = { (const UCHAR *)&qid, sizeof(qid) };
        QTEE_BUF_OUT ob_q = { (UCHAR *)&qver, sizeof(qver), 0u };
        if (NT_SUCCESS(QteeInvokeRaw(oo_feat[0], QTEE_FEATURE_VER_OP_GET,
                                     1u, &ib_q, 1u, &ob_q, 0u, NULL, 0u, NULL,
                                     &scm_ret, &qtee_res)) &&
            qtee_res == 0 && ob_q.ActualLen >= sizeof(qver)) {
            gFpQtee.QteeVersion = qver;
        }
        (VOID)QteeInvokeRaw(oo_feat[0], QTEE_OBJ_OP_RELEASE,
                            0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
    }

    /* Open CAppLoader (UID 122) */
    df_u32 uid_loader = QTEE_APP_LOADER_UID;
    QTEE_BUF_IN ib_loader = { (const UCHAR *)&uid_loader, sizeof(uid_loader) };
    ULONG oo_loader[1] = { QTEE_OBJ_NULL };
    st = QteeInvokeRaw(gFpQtee.ClientEnvId, QTEE_CLIENT_ENV_OP_OPEN,
                       1u, &ib_loader, 0u, NULL, 0u, NULL, 1u, oo_loader,
                       &scm_ret, &qtee_res);
    InfoOut->NtStatus = (df_i32)st;
    InfoOut->ScmRet = (df_i32)scm_ret;
    InfoOut->QteeResult = (df_i32)qtee_res;
    if (NT_SUCCESS(st) && qtee_res == 0 && oo_loader[0] != QTEE_OBJ_NULL) {
        gFpQtee.AppLoaderId = oo_loader[0];
    }

    gFpQtee.Ready = TRUE;
    InfoOut->Ready = 1u;
    InfoOut->ShmBridgeEnabled = gFpQtee.ShmBridgeEnabled ? 1u : 0u;
    InfoOut->ClientEnvId = gFpQtee.ClientEnvId;
    InfoOut->AppLoaderId = gFpQtee.AppLoaderId;
    InfoOut->QteeVersion = gFpQtee.QteeVersion;
    return STATUS_SUCCESS;
}

NTSTATUS DadaFpQteeLoadTa(const CHAR *Name, const UCHAR *ElfData, ULONG ElfSize, DADA_FP_LOAD_TA_REP *RepOut) {
    QteeEnsureLocks();
    if (!Name || !RepOut) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(RepOut, sizeof(*RepOut));
    RepOut->TaMemSlot = MAXULONG;

    if (!gFpQtee.Ready) {
        DADA_FP_QTEE_INFO info;
        NTSTATUS ist = DadaFpQteeInit(&info);
        if (!NT_SUCCESS(ist)) {
            RepOut->NtStatus = (df_i32)ist;
            RepOut->QteeResult = info.QteeResult;
            return ist;
        }
    }
    if (gFpQtee.AppLoaderId == QTEE_OBJ_NULL) {
        RepOut->NtStatus = (df_i32)STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    /* Name without trailing NUL (e.g. "fpapp" = 5 bytes) */
    ULONG name_len = 0u;
    while (name_len < 31u && Name[name_len] != '\0') name_len++;
    if (name_len == 0u) {
        RepOut->NtStatus = (df_i32)STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    /* Release previous TA object if reloading */
    if (gFpQtee.AppObjId != QTEE_OBJ_NULL) {
        (VOID)QteeInvokeRaw(gFpQtee.AppObjId, QTEE_OBJ_OP_RELEASE,
                            0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
        gFpQtee.AppObjId = QTEE_OBJ_NULL;
    }
    if (gFpQtee.TaMemObjId != QTEE_OBJ_NULL) {
        (VOID)DadaFpQteeFreeMemObj(gFpQtee.TaMemObjId);
        gFpQtee.TaMemObjId = QTEE_OBJ_NULL;
        gFpQtee.TaMemSlot = MAXULONG;
        gFpQtee.AuxTaMemSlot = MAXULONG;
    }

    /* 1. Try lookupTA (op = 2, counts = 0x1011: IB=name, OB=u32 state, OO=AppObjId) */
    df_u32 state_out = 0u;
    ULONG oo_app[1] = { QTEE_OBJ_NULL };
    LONG scm_ret = 0, qtee_res = 0;
    QTEE_BUF_IN ib_name = { (const UCHAR *)Name, name_len };
    QTEE_BUF_OUT ob_state = { (UCHAR *)&state_out, sizeof(state_out), 0u };
    NTSTATUS st = QteeInvokeRaw(gFpQtee.AppLoaderId, QTEE_APP_LOADER_OP_LOOKUP_TA,
                                1u, &ib_name, 1u, &ob_state, 0u, NULL, 1u, oo_app,
                                &scm_ret, &qtee_res);
    RepOut->LookupState = state_out;
    if (NT_SUCCESS(st) && qtee_res == 0 && oo_app[0] != QTEE_OBJ_NULL) {
        gFpQtee.AppObjId = oo_app[0];
        RepOut->NtStatus = (df_i32)STATUS_SUCCESS;
        RepOut->QteeResult = 0;
        RepOut->AppObjId = gFpQtee.AppObjId;
        return STATUS_SUCCESS;
    }

    if (!ElfData || ElfSize == 0u || ElfSize > QTEE_MAX_SHM_SIZE) {
        RepOut->NtStatus = (df_i32)(NT_SUCCESS(st) ? STATUS_NOT_FOUND : st);
        RepOut->QteeResult = (df_i32)qtee_res;
        return (NTSTATUS)RepOut->NtStatus;
    }

    /* 2. Allocate SHM-bridged IMemRegion & invoke loadFromBuffer (op = 0, counts = 0x1101) */
    ULONG slot = 0u, mem_obj = 0u;
    st = QteeAllocMemSlot(ElfSize, FALSE, &slot, &mem_obj);
    if (!NT_SUCCESS(st)) {
        RepOut->NtStatus = (df_i32)st;
        return st;
    }
    RtlCopyMemory(gFpQtee.MemSlots[slot].Dma.Vaddr, ElfData, ElfSize);
    KeMemoryBarrier();

    ULONG io_mem[1] = { mem_obj };
    oo_app[0] = QTEE_OBJ_NULL;
    st = QteeInvokeRaw(gFpQtee.AppLoaderId, QTEE_APP_LOADER_OP_LOAD_BUF,
                       1u, &ib_name, 0u, NULL, 1u, io_mem, 1u, oo_app,
                       &scm_ret, &qtee_res);
    RepOut->NtStatus = (df_i32)st;
    RepOut->QteeResult = (df_i32)qtee_res;
    if (NT_SUCCESS(st) && qtee_res == 0 && oo_app[0] != QTEE_OBJ_NULL) {
        gFpQtee.AppObjId = oo_app[0];
        gFpQtee.TaMemObjId = mem_obj;
        gFpQtee.TaMemSlot = slot;
        RepOut->AppObjId = gFpQtee.AppObjId;
        RepOut->TaMemSlot = slot;
        return STATUS_SUCCESS;
    }

    (VOID)DadaFpQteeFreeMemObj(mem_obj);
    return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
}

NTSTATUS DadaFpQteeSendCmd(
    const UCHAR *ReqBuf,
    ULONG ReqLen,
    UCHAR *RspBuf,
    ULONG RspLen,
    LONG *ScmRetOut,
    LONG *QteeResOut)
{
    QteeEnsureLocks();
    if (!ReqBuf || ReqLen == 0u || !RspBuf || RspLen == 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!gFpQtee.Ready || gFpQtee.AppObjId == QTEE_OBJ_NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (AlignUp8(ReqLen) + AlignUp8(RspLen) > QTEE_INBUF_SIZE - 4096u) {
        return STATUS_INVALID_PARAMETER;
    }

    UCHAR *req_echo = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, ReqLen, QTEE_POOL_TAG);
    if (!req_echo) return STATUS_INSUFFICIENT_RESOURCES;

    df_u32 is64 = 1u;
    QTEE_BUF_IN ib[4] = {
        { ReqBuf, ReqLen },
        { RspBuf, RspLen },
        { NULL, 0u },
        { (const UCHAR *)&is64, sizeof(is64) }
    };
    QTEE_BUF_OUT ob[2] = {
        { req_echo, ReqLen, 0u },
        { RspBuf, RspLen, 0u }
    };
    ULONG io[4] = { QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL };

    NTSTATUS st = QteeInvokeRaw(gFpQtee.AppObjId, QTEE_QSEECOM_SEND_CMD_OP,
                                4u, ib, 2u, ob, 4u, io, 0u, NULL,
                                ScmRetOut, QteeResOut);
    ExFreePoolWithTag(req_echo, QTEE_POOL_TAG);
    return st;
}

VOID DadaFpQteeAuxCloseTa(VOID) {
    QteeEnsureLocks();
    if (gFpQtee.AuxAppObjId != QTEE_OBJ_NULL) {
        (VOID)QteeInvokeRaw(gFpQtee.AuxAppObjId, QTEE_OBJ_OP_RELEASE,
                            0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
        gFpQtee.AuxAppObjId = QTEE_OBJ_NULL;
    }
    if (gFpQtee.AuxTaMemObjId != QTEE_OBJ_NULL) {
        (VOID)DadaFpQteeFreeMemObj(gFpQtee.AuxTaMemObjId);
        gFpQtee.AuxTaMemObjId = QTEE_OBJ_NULL;
        gFpQtee.AuxTaMemSlot = MAXULONG;
    }
}

NTSTATUS DadaFpQteeAuxLoadTa(const CHAR *Name, const UCHAR *ElfData, ULONG ElfSize, DADA_FP_LOAD_TA_REP *RepOut) {
    QteeEnsureLocks();
    if (!Name || !RepOut) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(RepOut, sizeof(*RepOut));
    RepOut->TaMemSlot = MAXULONG;

    if (!gFpQtee.Ready) {
        DADA_FP_QTEE_INFO info;
        NTSTATUS ist = DadaFpQteeInit(&info);
        if (!NT_SUCCESS(ist)) {
            RepOut->NtStatus = (df_i32)ist;
            RepOut->QteeResult = info.QteeResult;
            return ist;
        }
    }
    if (gFpQtee.AppLoaderId == QTEE_OBJ_NULL) {
        RepOut->NtStatus = (df_i32)STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    ULONG name_len = 0u;
    while (name_len < 31u && Name[name_len] != '\0') name_len++;
    if (name_len == 0u) {
        RepOut->NtStatus = (df_i32)STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    DadaFpQteeAuxCloseTa();

    /* 1. Try lookupTA first (does NOT disturb primary fingerpr_da TA) */
    df_u32 state_out = 0u;
    ULONG oo_app[1] = { QTEE_OBJ_NULL };
    LONG scm_ret = 0, qtee_res = 0;
    QTEE_BUF_IN ib_name = { (const UCHAR *)Name, name_len };
    QTEE_BUF_OUT ob_state = { (UCHAR *)&state_out, sizeof(state_out), 0u };
    NTSTATUS st = QteeInvokeRaw(gFpQtee.AppLoaderId, QTEE_APP_LOADER_OP_LOOKUP_TA,
                                1u, &ib_name, 1u, &ob_state, 0u, NULL, 1u, oo_app,
                                &scm_ret, &qtee_res);
    RepOut->LookupState = state_out;
    if (NT_SUCCESS(st) && qtee_res == 0 && oo_app[0] != QTEE_OBJ_NULL) {
        gFpQtee.AuxAppObjId = oo_app[0];
        RepOut->NtStatus = (df_i32)STATUS_SUCCESS;
        RepOut->QteeResult = 0;
        RepOut->AppObjId = gFpQtee.AuxAppObjId;
        return STATUS_SUCCESS;
    }

    if (!ElfData || ElfSize == 0u || ElfSize > QTEE_MAX_SHM_SIZE) {
        RepOut->NtStatus = (df_i32)(NT_SUCCESS(st) ? STATUS_NOT_FOUND : st);
        RepOut->QteeResult = (df_i32)qtee_res;
        return (NTSTATUS)RepOut->NtStatus;
    }

    /* 2. Load from buffer via CAppLoader::loadFromBuffer */
    ULONG slot = 0u, mem_obj = 0u;
    st = QteeAllocMemSlot(ElfSize, FALSE, &slot, &mem_obj);
    if (!NT_SUCCESS(st)) {
        RepOut->NtStatus = (df_i32)st;
        return st;
    }
    RtlCopyMemory(gFpQtee.MemSlots[slot].Dma.Vaddr, ElfData, ElfSize);
    KeMemoryBarrier();

    ULONG io_mem[1] = { mem_obj };
    oo_app[0] = QTEE_OBJ_NULL;
    st = QteeInvokeRaw(gFpQtee.AppLoaderId, QTEE_APP_LOADER_OP_LOAD_BUF,
                       1u, &ib_name, 0u, NULL, 1u, io_mem, 1u, oo_app,
                       &scm_ret, &qtee_res);
    RepOut->NtStatus = (df_i32)st;
    RepOut->QteeResult = (df_i32)qtee_res;
    if (NT_SUCCESS(st) && qtee_res == 0 && oo_app[0] != QTEE_OBJ_NULL) {
        gFpQtee.AuxAppObjId = oo_app[0];
        gFpQtee.AuxTaMemObjId = mem_obj;
        gFpQtee.AuxTaMemSlot = slot;
        RepOut->AppObjId = gFpQtee.AuxAppObjId;
        RepOut->TaMemSlot = slot;
        return STATUS_SUCCESS;
    }

    (VOID)DadaFpQteeFreeMemObj(mem_obj);
    return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
}

NTSTATUS DadaFpQteeAuxSendCmd(
    const UCHAR *ReqBuf,
    ULONG ReqLen,
    UCHAR *RspBuf,
    ULONG RspLen,
    LONG *ScmRetOut,
    LONG *QteeResOut)
{
    QteeEnsureLocks();
    if (!ReqBuf || ReqLen == 0u || !RspBuf || RspLen == 0u) return STATUS_INVALID_PARAMETER;
    if (!gFpQtee.Ready || gFpQtee.AuxAppObjId == QTEE_OBJ_NULL) return STATUS_DEVICE_NOT_READY;
    if (AlignUp8(ReqLen) + AlignUp8(RspLen) > QTEE_INBUF_SIZE - 4096u) return STATUS_INVALID_PARAMETER;

    UCHAR *req_echo = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, ReqLen, QTEE_POOL_TAG);
    if (!req_echo) return STATUS_INSUFFICIENT_RESOURCES;

    df_u32 is64 = 1u;
    QTEE_BUF_IN ib[4] = {
        { ReqBuf, ReqLen },
        { RspBuf, RspLen },
        { NULL, 0u },
        { (const UCHAR *)&is64, sizeof(is64) }
    };
    QTEE_BUF_OUT ob[2] = {
        { req_echo, ReqLen, 0u },
        { RspBuf, RspLen, 0u }
    };
    ULONG io[4] = { QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL, QTEE_OBJ_NULL };

    NTSTATUS st = QteeInvokeRaw(gFpQtee.AuxAppObjId, QTEE_QSEECOM_SEND_CMD_OP,
                                4u, ib, 2u, ob, 4u, io, 0u, NULL,
                                ScmRetOut, QteeResOut);
    ExFreePoolWithTag(req_echo, QTEE_POOL_TAG);
    return st;
}

/*
 * KeyMint 3.0 / Gatekeeper Mink service channel inside keymaster64:
 *   ClientEnv::open(151 = CAppClient_UID)
 *     -> CAppClient::getAppObject("keymaster64") [op=0, counts=0x1001]
 *     -> IOpener::open(150 = CKeymasterApp_UID)  [op=0, counts=0x1001]
 *     -> IKeymasterService::sendCmd(ib, ob)      [op=0, counts=0x0011]
 */
static NTSTATUS QteeEnsureKmService(LONG *ScmRetOut, LONG *QteeResOut) {
    if (!gFpQtee.Ready) {
        DADA_FP_QTEE_INFO info;
        NTSTATUS ist = DadaFpQteeInit(&info);
        if (!NT_SUCCESS(ist)) {
            if (ScmRetOut) *ScmRetOut = info.ScmRet;
            if (QteeResOut) *QteeResOut = info.QteeResult;
            return ist;
        }
    }
    if (gFpQtee.KmSvcObjId != QTEE_OBJ_NULL) {
        return STATUS_SUCCESS;
    }

    LONG scm_ret = 0, qtee_res = 0;
    df_u32 uid_appclient = 151u; /* CAppClient_UID (0x97) */
    QTEE_BUF_IN ib_uid = { (const UCHAR *)&uid_appclient, sizeof(uid_appclient) };
    ULONG oo_ac[1] = { QTEE_OBJ_NULL };
    NTSTATUS st = QteeInvokeRaw(gFpQtee.ClientEnvId, QTEE_CLIENT_ENV_OP_OPEN,
                                1u, &ib_uid, 0u, NULL, 0u, NULL, 1u, oo_ac,
                                &scm_ret, &qtee_res);
    if (!NT_SUCCESS(st) || qtee_res != 0 || oo_ac[0] == QTEE_OBJ_NULL) {
        if (ScmRetOut) *ScmRetOut = scm_ret;
        if (QteeResOut) *QteeResOut = qtee_res;
        return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
    }
    ULONG app_client = oo_ac[0];

    static const CHAR km_name[] = "keymaster64";
    QTEE_BUF_IN ib_name = { (const UCHAR *)km_name, 11u };
    ULONG oo_app[1] = { QTEE_OBJ_NULL };
    st = QteeInvokeRaw(app_client, 0u,
                       1u, &ib_name, 0u, NULL, 0u, NULL, 1u, oo_app,
                       &scm_ret, &qtee_res);
    (VOID)QteeInvokeRaw(app_client, QTEE_OBJ_OP_RELEASE,
                        0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
    if (!NT_SUCCESS(st) || qtee_res != 0 || oo_app[0] == QTEE_OBJ_NULL) {
        if (ScmRetOut) *ScmRetOut = scm_ret;
        if (QteeResOut) *QteeResOut = qtee_res;
        return NT_SUCCESS(st) ? STATUS_NOT_FOUND : st;
    }

    df_u32 uid_km_svc = 150u; /* CKeymasterApp_UID (0x96) */
    QTEE_BUF_IN ib_svc = { (const UCHAR *)&uid_km_svc, sizeof(uid_km_svc) };
    ULONG oo_svc[1] = { QTEE_OBJ_NULL };
    st = QteeInvokeRaw(oo_app[0], 0u,
                       1u, &ib_svc, 0u, NULL, 0u, NULL, 1u, oo_svc,
                       &scm_ret, &qtee_res);
    if (!NT_SUCCESS(st) || qtee_res != 0 || oo_svc[0] == QTEE_OBJ_NULL) {
        (VOID)QteeInvokeRaw(oo_app[0], QTEE_OBJ_OP_RELEASE,
                            0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
        if (ScmRetOut) *ScmRetOut = scm_ret;
        if (QteeResOut) *QteeResOut = qtee_res;
        return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
    }

    gFpQtee.KmAppObjId = oo_app[0];
    gFpQtee.KmSvcObjId = oo_svc[0];
    return STATUS_SUCCESS;
}

NTSTATUS DadaFpQteeKmSendCmd(
    const UCHAR *ReqBuf,
    ULONG ReqLen,
    UCHAR *RspBuf,
    ULONG RspLen,
    ULONG *ActualRspLenOut,
    LONG *ScmRetOut,
    LONG *QteeResOut)
{
    QteeEnsureLocks();
    if (ActualRspLenOut) *ActualRspLenOut = 0u;
    if (!ReqBuf || ReqLen == 0u || !RspBuf || RspLen == 0u) return STATUS_INVALID_PARAMETER;
    if (AlignUp8(ReqLen) + AlignUp8(RspLen) > QTEE_INBUF_SIZE - 4096u) return STATUS_INVALID_PARAMETER;

    NTSTATUS st = QteeEnsureKmService(ScmRetOut, QteeResOut);
    if (!NT_SUCCESS(st)) return st;

    QTEE_BUF_IN ib[1] = { { ReqBuf, ReqLen } };
    QTEE_BUF_OUT ob[1] = { { RspBuf, RspLen, 0u } };
    st = QteeInvokeRaw(gFpQtee.KmSvcObjId, 0u,
                       1u, ib, 1u, ob, 0u, NULL, 0u, NULL,
                       ScmRetOut, QteeResOut);
    if (ActualRspLenOut) *ActualRspLenOut = ob[0].ActualLen;
    return st;
}

NTSTATUS DadaFpQteeListenerCreate(const DADA_FP_LISTENER_REQ *Req, DADA_FP_LISTENER_REP *Rep) {
    QteeEnsureLocks();
    if (!Req || !Rep) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(Rep, sizeof(*Rep));

    if (!gFpQtee.Ready) {
        DADA_FP_QTEE_INFO info;
        NTSTATUS ist = DadaFpQteeInit(&info);
        if (!NT_SUCCESS(ist)) {
            Rep->NtStatus = (df_i32)ist;
            Rep->QteeResult = info.QteeResult;
            return ist;
        }
    }

    ULONG shm_size = AlignUpPage(Req->ShmSize);
    if (Req->ListenerId == 0u || shm_size == 0u || shm_size > QTEE_MAX_SHM_SIZE) {
        Rep->NtStatus = (df_i32)STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_LISTENERS; i++) {
        if (gFpQtee.Listeners[i].Used && gFpQtee.Listeners[i].ListenerId == Req->ListenerId) {
            Rep->NtStatus = (df_i32)STATUS_SUCCESS;
            Rep->ShmSlot = gFpQtee.Listeners[i].MemSlotIdx;
            Rep->CboObjId = gFpQtee.Listeners[i].CboObjId;
            Rep->MemObjId = gFpQtee.Listeners[i].MemObjId;
            Rep->ShmSize = gFpQtee.MemSlots[gFpQtee.Listeners[i].MemSlotIdx].Dma.Size;
            Rep->Reused = 1u;
            KeReleaseSpinLock(&gFpQtee.Lock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    ULONG mslot = 0u, mem_obj = 0u;
    NTSTATUS st = QteeAllocMemSlot(shm_size, TRUE, &mslot, &mem_obj);
    if (!NT_SUCCESS(st)) {
        Rep->NtStatus = (df_i32)st;
        return st;
    }

    ULONG cbo_obj = 0u;
    ULONG lslot = QTEE_MAX_LISTENERS;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_LISTENERS; i++) {
        if (!gFpQtee.Listeners[i].Used) {
            lslot = i;
            cbo_obj = gFpQtee.NextLocalObjId++;
            gFpQtee.Listeners[i].Used = TRUE;
            gFpQtee.Listeners[i].Registered = FALSE;
            gFpQtee.Listeners[i].ListenerId = Req->ListenerId;
            gFpQtee.Listeners[i].CboObjId = cbo_obj;
            gFpQtee.Listeners[i].MemObjId = mem_obj;
            gFpQtee.Listeners[i].MemSlotIdx = mslot;
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    if (lslot == QTEE_MAX_LISTENERS) {
        (VOID)DadaFpQteeFreeMemObj(mem_obj);
        Rep->NtStatus = (df_i32)STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Opt-in registration via UID 87 (IRegisterListenerCBO) if needed */
    if (gFpQtee.RegObjId == QTEE_OBJ_NULL) {
        df_u32 uid_reg = 87u;
        QTEE_BUF_IN ib_reg = { (const UCHAR *)&uid_reg, sizeof(uid_reg) };
        ULONG oo_reg[1] = { QTEE_OBJ_NULL };
        LONG scm_ret = 0, qtee_res = 0;
        if (NT_SUCCESS(QteeInvokeRaw(gFpQtee.ClientEnvId, QTEE_CLIENT_ENV_OP_OPEN,
                                     1u, &ib_reg, 0u, NULL, 0u, NULL, 1u, oo_reg,
                                     &scm_ret, &qtee_res)) &&
            qtee_res == 0 && oo_reg[0] != QTEE_OBJ_NULL) {
            gFpQtee.RegObjId = oo_reg[0];
        }
    }

    if (gFpQtee.RegObjId != QTEE_OBJ_NULL) {
        df_u32 lid = Req->ListenerId;
        QTEE_BUF_IN ib_l = { (const UCHAR *)&lid, sizeof(lid) };
        ULONG io_l[2] = { cbo_obj, mem_obj };
        LONG scm_ret = 0, qtee_res = 0;
        st = QteeInvokeRaw(gFpQtee.RegObjId, 0u, 1u, &ib_l, 0u, NULL, 2u, io_l, 0u, NULL,
                           &scm_ret, &qtee_res);
        Rep->NtStatus = (df_i32)st;
        Rep->QteeResult = (df_i32)qtee_res;
        if (NT_SUCCESS(st) && qtee_res == 0) {
            KeAcquireSpinLock(&gFpQtee.Lock, &irql);
            gFpQtee.Listeners[lslot].Registered = TRUE;
            KeReleaseSpinLock(&gFpQtee.Lock, irql);
        }
    }

    Rep->ShmSlot = mslot;
    Rep->CboObjId = cbo_obj;
    Rep->MemObjId = mem_obj;
    Rep->ShmSize = shm_size;
    return STATUS_SUCCESS;
}

NTSTATUS DadaFpQteeCbWait(ULONG TimeoutMs, DADA_FP_CB_EVENT *EvOut) {
    QteeEnsureLocks();
    if (!EvOut) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(EvOut, sizeof(*EvOut));
    if (TimeoutMs > 10000u) TimeoutMs = 10000u;

    for (ULONG attempt = 0; attempt < 2u; attempt++) {
        KIRQL irql;
        BOOLEAN found = FALSE;
        BOOLEAN any_more = FALSE;
        KeAcquireSpinLock(&gFpQtee.Lock, &irql);
        for (ULONG i = 0; i < QTEE_MAX_PENDING_CBS; i++) {
            if (gFpQtee.PendingCbs[i].Used && !gFpQtee.PendingCbs[i].Dispatched) {
                if (!found) {
                    gFpQtee.PendingCbs[i].Dispatched = TRUE;
                    EvOut->CbId = gFpQtee.PendingCbs[i].CbId;
                    EvOut->ListenerId = gFpQtee.PendingCbs[i].ListenerId;
                    EvOut->ShmSlot = gFpQtee.PendingCbs[i].ShmSlot;
                    EvOut->Op = gFpQtee.PendingCbs[i].Op;
                    EvOut->ShmSize = gFpQtee.PendingCbs[i].ShmSize;
                    found = TRUE;
                } else {
                    any_more = TRUE;
                }
            }
        }
        if (!any_more) KeClearEvent(&gFpQtee.CbAvailEvent);
        KeReleaseSpinLock(&gFpQtee.Lock, irql);

        if (found) return STATUS_SUCCESS;
        if (attempt > 0u || TimeoutMs == 0u) break;

        LARGE_INTEGER delay;
        delay.QuadPart = -(LONGLONG)TimeoutMs * 10000LL;
        if (KeWaitForSingleObject(&gFpQtee.CbAvailEvent, Executive, KernelMode, FALSE, &delay) != STATUS_SUCCESS) {
            return STATUS_IO_TIMEOUT;
        }
    }
    return STATUS_IO_TIMEOUT;
}

NTSTATUS DadaFpQteeCbReply(const DADA_FP_CB_REPLY *Rep) {
    QteeEnsureLocks();
    if (!Rep) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    NTSTATUS st = STATUS_NOT_FOUND;

    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_PENDING_CBS; i++) {
        if (gFpQtee.PendingCbs[i].Used && gFpQtee.PendingCbs[i].CbId == Rep->CbId) {
            gFpQtee.PendingCbs[i].QteeResult = Rep->QteeResult;
            gFpQtee.PendingCbs[i].Completed = TRUE;
            KeSetEvent(&gFpQtee.PendingCbs[i].DoneEvent, IO_NO_INCREMENT, FALSE);
            st = STATUS_SUCCESS;
            break;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
    return st;
}

NTSTATUS DadaFpQteeShmRead(ULONG Slot, ULONG Offset, UCHAR *Dst, ULONG Len) {
    QteeEnsureLocks();
    if (Slot >= QTEE_MAX_MEM_SLOTS || !Dst || Len == 0u || Len > DADA_FP_MAX_SHM_IO) {
        return STATUS_INVALID_PARAMETER;
    }
    KIRQL irql;
    NTSTATUS st = STATUS_INVALID_DEVICE_STATE;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    if (gFpQtee.MemSlots[Slot].Used && gFpQtee.MemSlots[Slot].Dma.Vaddr) {
        ULONG sz = gFpQtee.MemSlots[Slot].Dma.Size;
        if (Offset <= sz && Len <= sz - Offset) {
            KeMemoryBarrier();
            RtlCopyMemory(Dst, gFpQtee.MemSlots[Slot].Dma.Vaddr + Offset, Len);
            st = STATUS_SUCCESS;
        } else {
            st = STATUS_INVALID_PARAMETER;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
    return st;
}

NTSTATUS DadaFpQteeShmWrite(ULONG Slot, ULONG Offset, const UCHAR *Src, ULONG Len) {
    QteeEnsureLocks();
    if (Slot >= QTEE_MAX_MEM_SLOTS || !Src || Len == 0u || Len > DADA_FP_MAX_SHM_IO) {
        return STATUS_INVALID_PARAMETER;
    }
    KIRQL irql;
    NTSTATUS st = STATUS_INVALID_DEVICE_STATE;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    if (gFpQtee.MemSlots[Slot].Used && gFpQtee.MemSlots[Slot].Dma.Vaddr) {
        ULONG sz = gFpQtee.MemSlots[Slot].Dma.Size;
        if (Offset <= sz && Len <= sz - Offset) {
            RtlCopyMemory(gFpQtee.MemSlots[Slot].Dma.Vaddr + Offset, Src, Len);
            KeMemoryBarrier();
            st = STATUS_SUCCESS;
        } else {
            st = STATUS_INVALID_PARAMETER;
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
    return st;
}

VOID DadaFpQteeFillSnapshot(DADA_FP_SNAPSHOT *Snap) {
    if (!Snap) return;
    if (InterlockedCompareExchange(&gFpQtee.LockInit, 2, 2) != 2) {
        return;
    }
    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    Snap->QteeReady = gFpQtee.Ready ? 1u : 0u;
    Snap->ShmBridgeEnabled = gFpQtee.ShmBridgeEnabled ? 1u : 0u;
    Snap->ClientEnvId = gFpQtee.ClientEnvId;
    Snap->AppLoaderId = gFpQtee.AppLoaderId;
    Snap->AppObjId = gFpQtee.AppObjId;

    ULONG active_mem = 0u;
    for (ULONG i = 0; i < QTEE_MAX_MEM_SLOTS; i++) {
        if (gFpQtee.MemSlots[i].Used) active_mem++;
    }
    Snap->ActiveMemSlots = active_mem;

    ULONG reg_listeners = 0u;
    for (ULONG i = 0; i < QTEE_MAX_LISTENERS; i++) {
        if (gFpQtee.Listeners[i].Used) reg_listeners++;
    }
    Snap->ListenerRingCount = reg_listeners;
    Snap->CbTraceCount = gFpQtee.CbTraceCount;
    for (ULONG i = 0; i < gFpQtee.CbTraceCount && i < DADA_FP_CB_TRACE_CAP; i++) {
        ULONG start = (gFpQtee.CbTraceHead >= gFpQtee.CbTraceCount)
                      ? (gFpQtee.CbTraceHead - gFpQtee.CbTraceCount)
                      : 0u;
        ULONG idx = (start + i) % DADA_FP_CB_TRACE_CAP;
        Snap->CbTraces[i] = gFpQtee.CbTraces[idx];
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);
}

VOID DadaFpQteeCleanup(VOID) {
    if (InterlockedCompareExchange(&gFpQtee.LockInit, 2, 2) != 2) {
        return;
    }

    KIRQL irql;
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_PENDING_CBS; i++) {
        if (gFpQtee.PendingCbs[i].Used) {
            gFpQtee.PendingCbs[i].QteeResult = (LONG)QTEE_MSG_ERROR_UNAVAIL;
            gFpQtee.PendingCbs[i].Completed = TRUE;
            KeSetEvent(&gFpQtee.PendingCbs[i].DoneEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    KeWaitForSingleObject(&gFpQtee.InvokeMutex, Executive, KernelMode, FALSE, NULL);
    if (gFpQtee.Ready) {
        if (gFpQtee.KmSvcObjId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.KmSvcObjId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.KmSvcObjId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.KmAppObjId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.KmAppObjId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.KmAppObjId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.AuxAppObjId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.AuxAppObjId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.AuxAppObjId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.AppObjId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.AppObjId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.AppObjId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.AppLoaderId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.AppLoaderId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.AppLoaderId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.RegObjId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.RegObjId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.RegObjId = QTEE_OBJ_NULL;
        }
        if (gFpQtee.ClientEnvId != QTEE_OBJ_NULL) {
            (VOID)QteeInvokeRaw(gFpQtee.ClientEnvId, QTEE_OBJ_OP_RELEASE,
                                0u, NULL, 0u, NULL, 0u, NULL, 0u, NULL, NULL, NULL);
            gFpQtee.ClientEnvId = QTEE_OBJ_NULL;
        }
    }

    FP_QTEE_DMA_BUF to_free[QTEE_MAX_MEM_SLOTS];
    RtlZeroMemory(to_free, sizeof(to_free));
    KeAcquireSpinLock(&gFpQtee.Lock, &irql);
    for (ULONG i = 0; i < QTEE_MAX_MEM_SLOTS; i++) {
        if (gFpQtee.MemSlots[i].Used) {
            to_free[i] = gFpQtee.MemSlots[i].Dma;
            RtlZeroMemory(&gFpQtee.MemSlots[i], sizeof(gFpQtee.MemSlots[i]));
        }
    }
    RtlZeroMemory(gFpQtee.MapRefs, sizeof(gFpQtee.MapRefs));
    RtlZeroMemory(gFpQtee.Listeners, sizeof(gFpQtee.Listeners));
    gFpQtee.TaMemObjId = QTEE_OBJ_NULL;
    gFpQtee.TaMemSlot = MAXULONG;
    gFpQtee.Ready = FALSE;
    KeReleaseSpinLock(&gFpQtee.Lock, irql);

    for (ULONG i = 0; i < QTEE_MAX_MEM_SLOTS; i++) {
        if (to_free[i].Vaddr) {
            QteeFreeDmaBuf(&to_free[i]);
        }
    }
    QteeFreeDmaBuf(&gFpQtee.OutBuf);
    QteeFreeDmaBuf(&gFpQtee.InBuf);
    KeReleaseMutex(&gFpQtee.InvokeMutex, FALSE);
}

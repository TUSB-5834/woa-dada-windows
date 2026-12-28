/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm SM8750 ARM64 SMC64 + SHM Bridge + ICE HWKM keyslot programming. */

#include "winufs.h"
#include "qcom_scm_ice.h"

/* SMCCC 64-bit Standard SiP Call: type=0(STD), width=1(SMC64), owner=2(SIP) */
#define ARM_SMCCC_STD_SIP64(svc, cmd) \
    (0x42000000ULL | (((uint64_t)(svc) & 0xFFULL) << 8) | ((uint64_t)(cmd) & 0xFFULL))

#define QCOM_SCM_VAL                     0ULL
#define QCOM_SCM_RO                      1ULL
#define QCOM_SCM_RW                      2ULL

#define QCOM_SCM_ARGS1(a0) \
    (1ULL | ((a0) << 4))
#define QCOM_SCM_ARGS2(a0, a1) \
    (2ULL | ((a0) << 4) | ((a1) << 6))
#define QCOM_SCM_ARGS4(a0, a1, a2, a3) \
    (4ULL | ((a0) << 4) | ((a1) << 6) | ((a2) << 8) | ((a3) << 10))
#define QCOM_SCM_ARGS6(a0, a1, a2, a3, a4, a5) \
    (6ULL | ((a0) << 4) | ((a1) << 6) | ((a2) << 8) | ((a3) << 10) | ((a4) << 12) | ((a5) << 14))

#define QCOM_SCM_SVC_MP                  0x0CU
#define QCOM_SCM_MP_SHM_BRIDGE_DELETE    0x1DU
#define QCOM_SCM_MP_SHM_BRIDGE_CREATE    0x1EU

#define QCOM_SCM_SVC_ES                  0x10U
#define QCOM_SCM_ES_CONFIG_SET_ICE_KEY_V2 0x05U
#define QCOM_SCM_ES_CLEAR_ICE_KEY        0x06U
#define QCOM_SCM_ES_DERIVE_SW_SECRET     0x07U

#define QCOM_SCM_VMID_HLOS               0x03U
#define QCOM_SCM_PERM_RW                 0x06ULL
#define QCOM_SCM_SHM_SELF_OWNER          (1ULL << 1)
#define QCOM_SCM_SHM_SELF_OWNER_PERM_SH  2U
#define QCOM_SCM_SHM_NUM_VM_SHIFT        9U

#define QCOM_SCM_INTERRUPTED             1LL
#define QCOM_SCM_V2_EBUSY                (-12LL)

static void WinUfsSecureZero(void *Ptr, size_t Len)
{
    volatile uint8_t *p = (volatile uint8_t *)Ptr;
    while (Len--) {
        *p++ = 0;
    }
    WinUfsDmaWmb();
}

static void WinUfsSmcRaw(
    uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
    uint64_t *o0, uint64_t *o1, uint64_t *o2, uint64_t *o3, uint64_t *o6)
{
    /* Windows ARM64 reserves x18 for KPCR; SMCCC guarantees x18..x30 preserved. */
    register uint64_t r0 __asm__("x0") = a0;
    register uint64_t r1 __asm__("x1") = a1;
    register uint64_t r2 __asm__("x2") = a2;
    register uint64_t r3 __asm__("x3") = a3;
    register uint64_t r4 __asm__("x4") = a4;
    register uint64_t r5 __asm__("x5") = a5;
    register uint64_t r6 __asm__("x6") = a6;
    register uint64_t r7 __asm__("x7") = a7;

    __asm__ volatile(
        "smc #0\n"
        : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
        :
        : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");

    if (o0) *o0 = r0;
    if (o1) *o1 = r1;
    if (o2) *o2 = r2;
    if (o3) *o3 = r3;
    if (o6) *o6 = r6;
}

static int64_t WinUfsSmcInvoke(
    uint64_t fnId, uint64_t argInfo,
    uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t *res0, uint64_t *res1, uint64_t *res2)
{
    uint64_t cur0 = fnId;
    uint64_t cur6 = 0;
    uint64_t o0 = 0, o1 = 0, o2 = 0, o3 = 0, o6 = 0;
    ULONG busyRetry = 0;

    for (;;) {
        cur0 = fnId;
        cur6 = 0;
        do {
            WinUfsSmcRaw(cur0, argInfo, a0, a1, a2, a3, cur6, 0, &o0, &o1, &o2, &o3, &o6);
            if ((int64_t)o0 == QCOM_SCM_INTERRUPTED) {
                cur0 = o0;
                cur6 = o6;
            }
        } while ((int64_t)o0 == QCOM_SCM_INTERRUPTED);

        if ((int64_t)o0 == QCOM_SCM_V2_EBUSY && busyRetry < 20U) {
            busyRetry++;
            StorPortStallExecution(10000);
            continue;
        }
        break;
    }

    if (res0) *res0 = o1;
    if (res1) *res1 = o2;
    if (res2) *res2 = o3;
    return (int64_t)o0;
}

static int64_t WinUfsShmBridgeCreate(uint64_t PhysAddr, uint64_t Size, uint64_t *OutHandle)
{
    uint64_t pfnNs = PhysAddr | QCOM_SCM_PERM_RW;
    uint64_t ipfnS = PhysAddr | QCOM_SCM_PERM_RW;
    uint64_t szFlags = Size | (1ULL << QCOM_SCM_SHM_NUM_VM_SHIFT);
    uint64_t r0 = 0, r1 = 0;
    int64_t rc;

    *OutHandle = 0;
    rc = WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_MP, QCOM_SCM_MP_SHM_BRIDGE_CREATE),
        QCOM_SCM_ARGS4(QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
        pfnNs, ipfnS, szFlags, QCOM_SCM_VMID_HLOS,
        &r0, &r1, NULL);
    if (rc == 0 && r0 == 0) {
        *OutHandle = r1;
        return 0;
    }

    /* Fallback to SELF_OWNER mode if platform uses self-owned SHM bridge. */
    szFlags = Size | QCOM_SCM_SHM_SELF_OWNER | (QCOM_SCM_PERM_RW << QCOM_SCM_SHM_SELF_OWNER_PERM_SH);
    rc = WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_MP, QCOM_SCM_MP_SHM_BRIDGE_CREATE),
        QCOM_SCM_ARGS4(QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
        pfnNs, ipfnS, szFlags, 0ULL,
        &r0, &r1, NULL);
    if (rc == 0 && r0 == 0) {
        *OutHandle = r1;
        return 0;
    }

    return (rc != 0) ? rc : (int64_t)r0;
}

static void WinUfsShmBridgeDelete(uint64_t Handle)
{
    if (Handle == 0) {
        return;
    }
    (void)WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_MP, QCOM_SCM_MP_SHM_BRIDGE_DELETE),
        QCOM_SCM_ARGS1(QCOM_SCM_VAL),
        Handle, 0, 0, 0,
        NULL, NULL, NULL);
}

int64_t WinUfsScmProgramIceKey(
    PWINUFS_EXT Ext,
    uint32_t SlotIndex,
    const uint8_t *WrappedKey,
    uint32_t KeySize,
    int64_t *OutShmStatus)
{
    uint64_t bufHandle = 0;
    uint64_t extHandle = 0;
    uint64_t *extArgs;
    int64_t shmRc;
    int64_t rc;

    if (OutShmStatus) {
        *OutShmStatus = 0;
    }
    if (!Ext || !Ext->ScmBufPage || !Ext->ScmExtPage || !WrappedKey || KeySize != QCOM_SCM_WRAPPED_KEY_SIZE) {
        return -22;
    }

    WinUfsSecureZero(Ext->ScmBufPage, 4096U);
    RtlCopyMemory(Ext->ScmBufPage, WrappedKey, KeySize);

    extArgs = (uint64_t *)Ext->ScmExtPage;
    WinUfsSecureZero(extArgs, 4096U);
    /* args[3..5] = 0, 0, 0 */
    extArgs[0] = 0ULL;
    extArgs[1] = 0ULL;
    extArgs[2] = 0ULL;
    WinUfsDmaWmb();

    shmRc = WinUfsShmBridgeCreate(Ext->ScmBufPhys, 4096U, &bufHandle);
    if (OutShmStatus) {
        *OutShmStatus = shmRc;
    }
    (void)WinUfsShmBridgeCreate(Ext->ScmExtPhys, 4096U, &extHandle);

    /*
     * SM8750 uses HWKM v2 where each 512-bit AES-256-XTS key occupies two HWKM
     * slots: hwkmSlot = slot * 2 (matching AuxiliaryOS qcom_ice_translate_slot).
     * Clear CRYPTOCFG(slot) before programming, then enable AES-256-XTS 4 KiB DU.
     */
    uint32_t hwkmSlot = SlotIndex * 2U;
    ULONG cfgOff = QCOM_ICE_REG_CRYPTOCFG(SlotIndex);
    BOOLEAN hasIceMmio = (Ext->MmioBase != NULL && Ext->MmioLength >= (cfgOff + 4U));
    if (hasIceMmio) {
        WinUfsWriteReg(Ext, cfgOff, 0U);
        WinUfsDmaWmb();
    }

    rc = WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_ES, QCOM_SCM_ES_CONFIG_SET_ICE_KEY_V2),
        QCOM_SCM_ARGS6(QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
        (uint64_t)hwkmSlot,
        Ext->ScmBufPhys,
        (uint64_t)KeySize,
        Ext->ScmExtPhys,
        NULL, NULL, NULL);

    if (rc == 0 && hasIceMmio) {
        ULONG cfg = QCOM_ICE_HWKM_CFG_ENABLE | QCOM_ICE_HWKM_CFG_AES_256_XTS | QCOM_ICE_HWKM_CFG_DU_4096;
        WinUfsWriteReg(Ext, cfgOff, cfg);
        WinUfsDmaWmb();
    }

    WinUfsShmBridgeDelete(extHandle);
    WinUfsShmBridgeDelete(bufHandle);
    WinUfsSecureZero(Ext->ScmBufPage, 4096U);
    return rc;
}

int64_t WinUfsScmClearIceKey(PWINUFS_EXT Ext, uint32_t SlotIndex)
{
    UNREFERENCED_PARAMETER(Ext);
    return WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_ES, QCOM_SCM_ES_CLEAR_ICE_KEY),
        QCOM_SCM_ARGS2(QCOM_SCM_VAL, QCOM_SCM_VAL),
        (uint64_t)SlotIndex, 0ULL, 0ULL, 0ULL,
        NULL, NULL, NULL);
}

int64_t WinUfsScmDeriveSwSecret(
    PWINUFS_EXT Ext,
    const uint8_t *WrappedKey,
    uint32_t KeySize,
    uint8_t OutSecret[QCOM_SCM_SW_SECRET_SIZE])
{
    uint64_t bufHandle = 0;
    uint64_t outPhys;
    int64_t rc;

    if (!Ext || !Ext->ScmBufPage || !WrappedKey || !OutSecret || KeySize != QCOM_SCM_WRAPPED_KEY_SIZE) {
        return -22;
    }

    WinUfsSecureZero(OutSecret, QCOM_SCM_SW_SECRET_SIZE);
    WinUfsSecureZero(Ext->ScmBufPage, 4096U);
    RtlCopyMemory(Ext->ScmBufPage, WrappedKey, KeySize);
    WinUfsDmaWmb();

    outPhys = Ext->ScmBufPhys + 128ULL; /* 64-byte aligned output offset inside same SHM page */
    (void)WinUfsShmBridgeCreate(Ext->ScmBufPhys, 4096U, &bufHandle);

    rc = WinUfsSmcInvoke(
        ARM_SMCCC_STD_SIP64(QCOM_SCM_SVC_ES, QCOM_SCM_ES_DERIVE_SW_SECRET),
        QCOM_SCM_ARGS4(QCOM_SCM_RW, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
        Ext->ScmBufPhys, (uint64_t)KeySize, outPhys, (uint64_t)QCOM_SCM_SW_SECRET_SIZE,
        NULL, NULL, NULL);

    WinUfsDmaRmb();
    if (rc == 0) {
        RtlCopyMemory(OutSecret, Ext->ScmBufPage + 128U, QCOM_SCM_SW_SECRET_SIZE);
    }

    WinUfsShmBridgeDelete(bufHandle);
    WinUfsSecureZero(Ext->ScmBufPage, 4096U);
    return rc;
}

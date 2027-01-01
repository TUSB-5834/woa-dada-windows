/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 PASSIVE_LEVEL VCM, OIS, and PM8550 SPMI Flash module for Xiaomi 15 (dada).
 *
 * Implemented hardware blocks:
 *  - VCM:
 *    - Wide  (Lens 0): AK7316  on CCI0 M1 (0x0AC7B000, 7-bit 0x0C, 12-bit DAC 0..4095)
 *    - Tele3x(Lens 1): GT9764V on CCI1 M0 (0x0AC7C000, 7-bit 0x0C, 10-bit DAC 0..1023)
 *    - Ultra (Lens 2) & Front (Lens 3): fixed-focus -> STATUS_NOT_SUPPORTED
 *  - OIS:
 *    - Wide  (Lens 0): AK7323 is SSC/ADSP-owned APOIS (SPEC.md Section 3 boundary);
 *                      NEVER touches QUPv3_1 0xA8C000 (wcd939x 0x0E) or SSC I2C.
 *    - Tele3x(Lens 1): BU24619 Apps-direct on CCI1 M0 (7-bit 0x3C) with optional
 *                      .prog/.coeff/.mem load from C:\ProgramData\Dada\Isp\ and
 *                      graceful non-fatal fallback when blobs are absent.
 *  - Flash:
 *    - Audited against Xiaomi 15 (dada) DTB (dada.dtb, 5623 nodes): LM3644 and
 *      any CCI/I2C flash controller (0x63) are ABSENT; qcom,cci2@ac7d000 is empty.
 *      PM8550 SPMI 0x1EE (SID 1, base 0xEE00, qcom,qti-pm8350c-flash-led,
 *      MVFLASH_4CH) is the SOLE flash controller, bound via led_switch_2
 *      (mask 0x03: flash_0/1 <= 850 mA / 300 ms, torch_0/1 <= 100 mA) to
 *      Wide (cam-sensor0), Ultra (cam-sensor2), and Tele3x (cam-sensor3);
 *      Front (cam-sensor1) has no flash.
 *    - Verifies CNFG owner == 0 before any write, enforces hard safety caps via
 *      DadaFlashClampParams() (<= 300 ms flash_0/1, <= 1280 ms flash_2/3,
 *      <= 850/1500 mA flash, <= 100/500 mA torch), programs timer + current
 *      BEFORE strobe, clears fault/ramp IRQs, and provides DadaFlashForceOff()
 *      for D0Exit / CleanupAll / error paths.
 */
#include "actuator_ois_flash.h"
#include "../platform/pkg_dir.h"
#include "isp.h"
#include "../platform/lock.h"
#include <ntstrsafe.h>

NTSTATUS DadaIspTopPowerAcquire(VOID);
VOID     DadaIspTopPowerRelease(VOID);
BOOLEAN  DadaSensorBusIsLensActive(_In_ ULONG lens_id);

/* ---- CCI register & IRQ definitions (verified against i2c-qcom-cci.c & icp_pas.c) ---- */
#define CCI_HW_VERSION_OFF            0x0000u
#define CCI_RESET_CMD_OFF             0x0004u
#define CCI_QUEUE_START_OFF           0x0008u
#define CCI_HALT_REQ_OFF              0x0034u
#define CCI_IRQ_GLOBAL_CLEAR_0_OFF    0x0C00u
#define CCI_IRQ_CLEAR_0_OFF           0x0C08u
#define CCI_IRQ_STATUS_0_OFF          0x0C0Cu

#define CCI_IRQ_M0_RD_DONE            0x00000001u
#define CCI_IRQ_M0_Q0_REPORT          0x00000010u
#define CCI_IRQ_M0_ERR_MASK           0x18000EE6u
#define CCI_IRQ_M0_HALT_ACK           0x02000000u

#define CCI_IRQ_M1_RD_DONE            0x00001000u
#define CCI_IRQ_M1_Q0_REPORT          0x00010000u
#define CCI_IRQ_M1_ERR_MASK           0x60EE6000u
#define CCI_IRQ_M1_HALT_ACK           0x04000000u

#define CCI_IRQ_RST_DONE_ACK          0x01000000u

#define CCI_MASTER_0                  0u
#define CCI_MASTER_1                  1u

/* ---- VCM I2C definitions ---- */
#define VCM_SLAVE7_ADDR               0x0Cu

/* AK7316 (12-bit DAC shifted << 4 into 0x00/0x01, reg 0x02 control, reg 0x84/0x85 Hall ADC) */
#define AK7316_REG_POS_MSB            0x00u
#define AK7316_REG_POS_LSB            0x01u
#define AK7316_REG_CONT               0x02u
#define AK7316_REG_WHOAMI             0x03u
#define AK7316_REG_HALL_MSB           0x84u /* Verified in stock wide_i.bin rid=0x156d6 (2-byte Hall readout) */
#define AK7316_MODE_ACTIVE            0x00u
#define AK7316_MODE_SLEEP             0x20u /* Hall ADC + I2C DAC awake, coil H-bridge OFF (0 mA, silent) */
#define AK7316_MODE_STANDBY           0x40u
#define AK7316_DAC_MAX                4095u

/* GT9764V (10-bit bi-directional VCM: POR mid-spring rest = 512, reg 0x02 control, reg 0x06 AAC3) */
#define GT9764V_REG_IC_INFO           0x00u
#define GT9764V_REG_CONT              0x02u
#define GT9764V_REG_MSB               0x03u
#define GT9764V_REG_LSB               0x04u
#define GT9764V_REG_AAC_MODE          0x06u
#define GT9764V_MODE_ACTIVE           0x00u
#define GT9764V_MODE_POWERDOWN        0x01u
#define GT9764V_MODE_RING_CTRL        0x02u
#define GT9764V_AAC_MODE_AAC3         0x40u
#define GT9764V_REST_DAC              512u
#define GT9764V_DAC_MAX               1023u

/* ---- BU24619 OIS definitions (Tele 3x, CCI1 M0, stock 8-bit 0x78 -> 7-bit 0x3C) ---- */
#define BU24619_SLAVE7_ADDR           0x3Cu
#define BU24619_REG_FW_VERSION        0x6010u
#define BU24619_REG_BOOT_CFG0         0x6017u
#define BU24619_REG_BOOT_CFG1         0x6018u
#define BU24619_REG_BOOT_CFG2         0x6019u
#define BU24619_REG_SERVO_CTRL        0x6020u /* 0x00=OFF, 0x01=ON, 0x08=Centering */
#define BU24619_REG_MODE              0x6021u /* 0xEB init */
#define BU24619_REG_GYRO_CTRL         0x6023u /* 0x02=gyro cfg, 0x00=normal */
#define BU24619_REG_STATUS            0x6024u /* 0x81=bootrom ready, 0x01=DSP ready */
#define BU24619_REG_GYRO_REG_ADDR     0x6031u
#define BU24619_REG_GYRO_REG_VAL      0x6032u
#define BU24619_REG_SCENE_MODE        0x6060u /* 0x02=Still, 0x03=Movie */
#define BU24619_REG_CENTER_X          0x60B0u
#define BU24619_REG_CENTER_Y          0x60B2u
#define BU24619_REG_FW_DSP_START      0xF006u
#define BU24619_REG_FW_CHECKSUM       0xF008u
#define BU24619_REG_FW_DL_CTL         0xF010u
#define BU24619_FW_PROG_BASE_ADDR     0x0000u /* Stock OISDriver +0x58 */
#define BU24619_FW_COEFF_BASE_ADDR    0x1880u /* Stock OISDriver +0x5C */
#define BU24619_FW_MEM_BASE_ADDR      0x4000u /* Stock OISDriver +0x64 */
#define BU24619_MAX_BLOB_BYTES        (64u * 1024u)

/* ---- PM8550 SPMI Flash (0x1EE, 4-channel MVFLASH_4CH) register offsets ---- */
#define FLASH_TYPE_REG                0x04u
#define FLASH_TYPE_EXPECTED           0x18u
#define FLASH_SUBTYPE_REG             0x05u
#define FLASH_SUBTYPE_3CH             0x04u
#define FLASH_SUBTYPE_4CH             0x07u
#define FLASH_STATUS1_REG             0x06u
#define FLASH_STATUS2_REG             0x07u
#define FLASH_STATUS3_REG             0x09u
#define FLASH_INT_RT_STS_REG          0x10u
#define FLASH_INT_LATCHED_CLR_REG     0x14u
#define FLASH_INT_EN_CLR_REG          0x16u
#define FLASH_INT_LATCHED_STS_REG     0x18u
#define FLASH_INT_LED_FAULT_BIT       0x01u

#define FLASH_4CH_TIMER_BASE          0x3Eu /* + ch (0..3) */
#define FLASH_TIMER_EN_BIT            0x80u
#define FLASH_TIMER_STEP_MS           10u
#define FLASH_4CH_ITARGET_BASE        0x42u /* + ch (0..3) */
#define FLASH_4CH_MODULE_EN_REG       0x46u
#define FLASH_MODULE_EN_BIT           0x80u
#define FLASH_4CH_IRESOLUTION_REG     0x49u /* bit ch: 0 = 12.5 mA/step */
#define FLASH_4CH_STROBE_BASE         0x4Au /* + ch (0..3); 0x00 = SW strobe */
#define FLASH_4CH_CHAN_EN_REG         0x4Eu /* bits [3:0] */
#define DADA_FLASH_DEFAULT_CH_MASK    0x03u /* dada.dtb led_switch_2: flash_0 | flash_1 */

#define GCC_CAMERA_AHB_CBCR_OFF       0x26004u
#define CAMCC_CCI0_CBCR_OFF           0x11284u
#define CAMCC_CCI1_CBCR_OFF           0x112A0u
#define CAMCC_TITAN_TOP_STATUS_OFF    (DADA_CAMCC_TITAN_TOP_GDSC + 4u)

/* ---- Runtime state ---- */
typedef struct _DADA_FLASH_RUNTIME {
    BOOLEAN           Initialized;
    BOOLEAN           OwnershipOk;
    ULONG             SpmiOwner;
    ULONG             SpmiVersion;
    ULONG             Apid;
    PUCHAR            Observer;
    PUCHAR            Channel;
    DADA_FLASH_STATUS Status;
} DADA_FLASH_RUNTIME;

static WDFDEVICE          gHwDevice = NULL;
static WDFWAITLOCK        gFlashLock = NULL;
static WDFWAITLOCK        gBusLocks[2] = { NULL, NULL }; /* 0: CCI0 (Wide), 1: CCI1 (Tele3x) */
static DADA_VCM_STATUS    gVcmStatus[DADA_LENS_COUNT];
static DADA_OIS_STATUS    gOisStatus[DADA_LENS_COUNT];
static DADA_FLASH_RUNTIME gFlash = { 0 };
static BOOLEAN            gTeleOisStandaloneOwned = FALSE;
static volatile LONG      gTeleOisPowerCycled = 0;
static ULONG              gAk7316RestDac = 2016u;
static PEX_TIMER          gVcmHrTimer = NULL;
static KEVENT             gVcmHrEvent;
static BOOLEAN            gVcmHrEventInit = FALSE;

static VOID VcmHrTimerCallback(_In_ PEX_TIMER Timer, _In_opt_ PVOID Context) {
    UNREFERENCED_PARAMETER(Timer);
    if (Context) {
        KeSetEvent((PKEVENT)Context, IO_NO_INCREMENT, FALSE);
    }
}

static VOID VcmHighResSleepUs(ULONG us) {
    if (us <= 50u) {
        KeStallExecutionProcessor(us);
        return;
    }
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        if (!gVcmHrEventInit) {
            KeInitializeEvent(&gVcmHrEvent, SynchronizationEvent, FALSE);
            gVcmHrEventInit = TRUE;
        }
        if (!gVcmHrTimer) {
            gVcmHrTimer = ExAllocateTimer(VcmHrTimerCallback, &gVcmHrEvent, EX_TIMER_HIGH_RESOLUTION);
        }
        if (gVcmHrTimer) {
            EXT_SET_PARAMETERS params;
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            KeClearEvent(&gVcmHrEvent);
            (VOID)ExSetTimer(gVcmHrTimer, -((LONGLONG)us * 10LL), 0LL, &params);
            KeWaitForSingleObject(&gVcmHrEvent, Executive, KernelMode, FALSE, NULL);
            return;
        }
    }
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)us * 10LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static VOID WriteVcmDiagFile(_In_z_ const CHAR *text) {
    if (!text || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    SIZE_T len = 0;
    if (!NT_SUCCESS(RtlStringCbLengthA(text, 512u, &len)) || len == 0) return;

    UNICODE_STRING upath;
    RtlInitUnicodeString(&upath, L"\\??\\C:\\ProgramData\\Dada\\Isp\\vcm_diag.txt");
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &upath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE fh = NULL;
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(&fh, FILE_GENERIC_WRITE, &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OVERWRITE_IF,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0u);
    if (NT_SUCCESS(st) && fh != NULL) {
        (VOID)ZwWriteFile(fh, NULL, NULL, NULL, &iosb, (PVOID)text, (ULONG)len, NULL, NULL);
        ZwClose(fh);
    }
}

VOID DadaOisNotifyTelePowerCycle(VOID) {
    InterlockedExchange(&gTeleOisPowerCycled, 1);
}

static VOID OisSyncPowerCycleFlagLocked(VOID) {
    if (InterlockedExchange(&gTeleOisPowerCycled, 0) != 0) {
        gTeleOisStandaloneOwned = FALSE;
        gOisStatus[DADA_LENS_TELE3X].FwLoaded = 0u;
        gOisStatus[DADA_LENS_TELE3X].Mode = DADA_OIS_MODE_OFF;
    }
}

/* ---- Low-level MMIO & Wait Helpers ---- */
static __forceinline ULONG Rd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static __forceinline VOID Wr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static PUCHAR MapMmio(ULONGLONG phys, SIZE_T bytes, BOOLEAN readonly) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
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

static NTSTATUS PollReg(PUCHAR base, ULONG off, ULONG mask, ULONG expected, ULONG timeout_us) {
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        if ((Rd32(base, off) & mask) == expected) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        SleepUs(20u);
    }
}

static NTSTATUS EnsureWaitLock(WDFWAITLOCK *slot) {
    WDFWAITLOCK cur = (WDFWAITLOCK)ReadPointerNoFence((PVOID volatile *)slot);
    if (cur != NULL) return STATUS_SUCCESS;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    if (gHwDevice != NULL) {
        attrs.ParentObject = gHwDevice;
    }

    WDFWAITLOCK created = NULL;
    NTSTATUS st = WdfWaitLockCreate(&attrs, &created);
    if (!NT_SUCCESS(st)) return st;

    PVOID prev = InterlockedCompareExchangePointer((PVOID volatile *)slot, created, NULL);
    if (prev != NULL) {
        WdfObjectDelete(created);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS AcquireBusLock(ULONG bus_idx) {
    if (bus_idx >= 2u) return STATUS_INVALID_PARAMETER;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    NTSTATUS st = EnsureWaitLock(&gBusLocks[bus_idx]);
    if (!NT_SUCCESS(st)) return st;
    WdfWaitLockAcquire(gBusLocks[bus_idx], NULL);
    return STATUS_SUCCESS;
}

static VOID ReleaseBusLock(ULONG bus_idx) {
    if (bus_idx < 2u && gBusLocks[bus_idx] != NULL) {
        WdfWaitLockRelease(gBusLocks[bus_idx]);
    }
}

static NTSTATUS AcquireFlashLock(VOID) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    NTSTATUS st = EnsureWaitLock(&gFlashLock);
    if (!NT_SUCCESS(st)) return st;
    WdfWaitLockAcquire(gFlashLock, NULL);
    return STATUS_SUCCESS;
}

static VOID ReleaseFlashLock(VOID) {
    if (gFlashLock != NULL) {
        WdfWaitLockRelease(gFlashLock);
    }
}

/* ---- Safe Clock Gate Check & Standalone CCI/VCM Rail Bring-Up ---- */
static BOOLEAN IsCciClockReady(ULONG cci_index) {
    PUCHAR gcc = MapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, TRUE);
    if (!gcc) return FALSE;
    ULONG ahb = Rd32(gcc, GCC_CAMERA_AHB_CBCR_OFF);
    MmUnmapIoSpace(gcc, DADA_GCC_SIZE);

    /* SPEC.md Section 1.5: GCC_CAMERA_AHB_CBCR bit 31 (CLK_OFF) MUST be 0 before touching CAMCC */
    if (ahb & 0x80000000u) return FALSE;

    PUCHAR camcc = MapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, TRUE);
    if (!camcc) return FALSE;
    ULONG top_st = Rd32(camcc, CAMCC_TITAN_TOP_STATUS_OFF);
    ULONG cci_cbcr = Rd32(camcc, (cci_index == 0u) ? CAMCC_CCI0_CBCR_OFF : CAMCC_CCI1_CBCR_OFF);
    MmUnmapIoSpace(camcc, DADA_CAMCC_SIZE);

    if ((top_st & 0x10000u) == 0u) return FALSE;
    if ((cci_cbcr & 0x80000000u) != 0u) return FALSE;
    return TRUE;
}

typedef struct _VCM_STANDALONE_POWER {
    BOOLEAN Acquired;
    ULONG   SdaGpio;
    ULONG   SclGpio;
    ULONG   SavedSdaCtl;
    ULONG   SavedSclCtl;
    BOOLEAN PinsSaved;
} VCM_STANDALONE_POWER;

static __forceinline USHORT Rd16(PUCHAR base, ULONG off) {
    return READ_REGISTER_USHORT((volatile USHORT *)(base + off));
}

static ULONG VcmCmdDbLookup(PUCHAR db, const CHAR *name) {
    ULONG key[2] = { 0u, 0u };
    for (ULONG i = 0; i < 8u && name[i]; i++) {
        key[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i & 3u));
    }
    if (Rd32(db, 4u) != 0x0C0330DBu) return 0u;
    for (ULONG h = 0; h < 8u; h++) {
        ULONG sh = 8u + h * 16u;
        USHORT slv = Rd16(db, sh);
        USHORT cnt = Rd16(db, sh + 6u);
        ULONG start = 144u + Rd16(db, sh + 2u);
        if (!slv || cnt > 2048u || start + (ULONG)cnt * 24u > DADA_CMD_DB_SIZE) continue;
        for (ULONG i = 0; i < cnt; i++) {
            ULONG e = start + i * 24u;
            if (Rd32(db, e) != key[0] || Rd32(db, e + 4u) != key[1]) continue;
            return Rd32(db, e + 16u);
        }
    }
    return 0u;
}

static NTSTATUS VcmRpmhEnableRail(PUCHAR db, PUCHAR rsc, const CHAR *name, ULONG mv, BOOLEAN *out_changed) {
    if (out_changed) *out_changed = FALSE;
    ULONG addr = VcmCmdDbLookup(db, name);
    if (!addr) return STATUS_NOT_FOUND;

    ULONG major = (Rd32(rsc, 0u) >> 16) & 0xFFu;
    ULONG wait_off = (major == 3u) ? 0x20u : 0x10u;
    ULONG ctrl_off = wait_off + 4u;
    ULONG state_off = wait_off + 8u;
    ULONG en_off = wait_off + 12u;
    ULONG msg_off = (major == 3u) ? 0x34u : 0x30u;
    ULONG stride = (major == 3u) ? 24u : 20u;

    PLATFORM_LOCK_GUARD guard = {0};
    NTSTATUS st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG slot = MAXULONG;
    for (ULONG i = 0; i < 3u; i++) {
        ULONG b = 0x0D00u + i * 0x02A0u;
        if (!Rd32(rsc, b + ctrl_off) && !Rd32(rsc, b + en_off) && !Rd32(rsc, b + wait_off) &&
            (Rd32(rsc, b + state_off) & 1u) && !(Rd32(rsc, 0x0D04u) & (1u << i))) {
            slot = i;
            break;
        }
    }
    if (slot == MAXULONG) {
        (VOID)PlatformLockRelease(&guard);
        return STATUS_DEVICE_BUSY;
    }

    ULONG base = 0x0D00u + slot * 0x02A0u;
    ULONG saved_irq = Rd32(rsc, 0x0D00u);
    Wr32(rsc, 0x0D00u, saved_irq & ~(1u << slot));

    /* Read current RPMh votes (+0 voltage, +8 mode, +4 enable) matching SbRpmhVoteRail */
    const ULONG addrs[3] = { addr + 0u, addr + 8u, addr + 4u };
    ULONG orig[3] = { 0u, 0u, 0u };
    for (ULONG i = 0; i < 3u; i++) {
        ULONG off = base + msg_off + i * stride;
        Wr32(rsc, off, 0x00000108u); /* READ_ACK */
        Wr32(rsc, off + 4u, addrs[i]);
        Wr32(rsc, off + 8u, 0u);
    }
    Wr32(rsc, base + wait_off, 0x7u);
    Wr32(rsc, base + en_off, 0x7u);
    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0x01010000u);

    BOOLEAN rd_done = FALSE;
    const ULONGLONG rd_deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < rd_deadline) {
        rd_done = TRUE;
        for (ULONG i = 0; i < 3u; i++) {
            if ((Rd32(rsc, base + msg_off + 12u + i * stride) & 0x00010100u) != 0x00010100u) {
                rd_done = FALSE;
                break;
            }
        }
        if (rd_done && Rd32(rsc, base + state_off) != 0u) break;
        rd_done = FALSE;
        SleepUs(100u);
    }
    if (rd_done) {
        for (ULONG i = 0; i < 3u; i++) {
            orig[i] = Rd32(rsc, base + msg_off + 16u + i * stride);
        }
    }

    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0u);
    Wr32(rsc, base + en_off, 0u);
    Wr32(rsc, base + wait_off, 0u);
    Wr32(rsc, 0x0D08u, 1u << slot);
    (VOID)PollReg(rsc, 0x0D04u, 1u << slot, 0u, 10000u);

    if (rd_done && orig[0] >= mv && (orig[1] & 7u) == 7u && (orig[2] & 1u) == 1u) {
        Wr32(rsc, 0x0D00u, saved_irq);
        return PlatformLockRelease(&guard);
    }

    /* Program voltage (+0), NPM mode (+8 = 7), and enable (+4 = 1) matching SbRpmhVoteRail */
    const ULONG target_mv = (rd_done && orig[0] > mv) ? orig[0] : mv;
    const ULONG vals[3]   = { target_mv, 7u, 1u };
    for (ULONG i = 0; i < 3u; i++) {
        ULONG off = base + msg_off + i * stride;
        Wr32(rsc, off, 0x00010108u); /* WRITE_ACK */
        Wr32(rsc, off + 4u, addrs[i]);
        Wr32(rsc, off + 8u, vals[i]);
    }
    Wr32(rsc, base + wait_off, 0x7u);
    Wr32(rsc, base + en_off, 0x7u);
    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0x01010000u);

    BOOLEAN done = FALSE;
    const ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < deadline) {
        done = TRUE;
        for (ULONG i = 0; i < 3u; i++) {
            if ((Rd32(rsc, base + msg_off + 12u + i * stride) & 0x00010100u) != 0x00010100u) {
                done = FALSE;
                break;
            }
        }
        if (done && Rd32(rsc, base + state_off) != 0u) break;
        done = FALSE;
        SleepUs(100u);
    }

    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0u);
    Wr32(rsc, base + en_off, 0u);
    Wr32(rsc, base + wait_off, 0u);
    Wr32(rsc, 0x0D08u, 1u << slot);
    (VOID)PollReg(rsc, 0x0D04u, 1u << slot, 0u, 10000u);
    Wr32(rsc, 0x0D00u, saved_irq);

    if (done && out_changed) *out_changed = TRUE;
    NTSTATUS rel = PlatformLockRelease(&guard);
    return done ? rel : STATUS_IO_TIMEOUT;
}

static VOID VcmRpmhDisableRail(PUCHAR db, PUCHAR rsc, const CHAR *name) {
    if (!db || !rsc || !name) return;
    ULONG addr = VcmCmdDbLookup(db, name);
    if (!addr) return;

    ULONG major = (Rd32(rsc, 0u) >> 16) & 0xFFu;
    ULONG wait_off = (major == 3u) ? 0x20u : 0x10u;
    ULONG ctrl_off = wait_off + 4u;
    ULONG state_off = wait_off + 8u;
    ULONG en_off = wait_off + 12u;
    ULONG msg_off = (major == 3u) ? 0x34u : 0x30u;
    ULONG stride = (major == 3u) ? 24u : 20u;

    PLATFORM_LOCK_GUARD guard = {0};
    if (!NT_SUCCESS(PlatformLockAcquire(&guard, FALSE))) return;

    ULONG slot = MAXULONG;
    for (ULONG i = 0; i < 3u; i++) {
        ULONG b = 0x0D00u + i * 0x02A0u;
        if (!Rd32(rsc, b + ctrl_off) && !Rd32(rsc, b + en_off) && !Rd32(rsc, b + wait_off) &&
            (Rd32(rsc, b + state_off) & 1u) && !(Rd32(rsc, 0x0D04u) & (1u << i))) {
            slot = i;
            break;
        }
    }
    if (slot == MAXULONG) {
        (VOID)PlatformLockRelease(&guard);
        return;
    }

    ULONG base = 0x0D00u + slot * 0x02A0u;
    ULONG saved_irq = Rd32(rsc, 0x0D00u);
    Wr32(rsc, 0x0D00u, saved_irq & ~(1u << slot));

    const ULONG addrs[3] = { addr + 0u, addr + 8u, addr + 4u };
    ULONG orig[3] = { 0u, 0u, 0u };
    for (ULONG i = 0; i < 3u; i++) {
        ULONG off = base + msg_off + i * stride;
        Wr32(rsc, off, 0x00000108u); /* READ_ACK */
        Wr32(rsc, off + 4u, addrs[i]);
        Wr32(rsc, off + 8u, 0u);
    }
    Wr32(rsc, base + wait_off, 0x7u);
    Wr32(rsc, base + en_off, 0x7u);
    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0x01010000u);

    BOOLEAN rd_done = FALSE;
    const ULONGLONG rd_deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < rd_deadline) {
        rd_done = TRUE;
        for (ULONG i = 0; i < 3u; i++) {
            if ((Rd32(rsc, base + msg_off + 12u + i * stride) & 0x00010100u) != 0x00010100u) {
                rd_done = FALSE;
                break;
            }
        }
        if (rd_done && Rd32(rsc, base + state_off) != 0u) break;
        rd_done = FALSE;
        SleepUs(100u);
    }
    if (rd_done) {
        for (ULONG i = 0; i < 3u; i++) {
            orig[i] = Rd32(rsc, base + msg_off + 16u + i * stride);
        }
    }

    Wr32(rsc, base + ctrl_off, 0x00010000u);
    Wr32(rsc, base + ctrl_off, 0u);
    Wr32(rsc, base + en_off, 0u);
    Wr32(rsc, base + wait_off, 0u);
    Wr32(rsc, 0x0D08u, 1u << slot);
    (VOID)PollReg(rsc, 0x0D04u, 1u << slot, 0u, 10000u);

    if (rd_done && (orig[2] & 1u) != 0u) {
        /* Preserve voltage & mode; clear only enable bit cleanly */
        const ULONG off_vals[3] = { orig[0], orig[1], 0u };
        for (ULONG i = 0; i < 3u; i++) {
            ULONG off = base + msg_off + i * stride;
            Wr32(rsc, off, 0x00010108u); /* WRITE_ACK */
            Wr32(rsc, off + 4u, addrs[i]);
            Wr32(rsc, off + 8u, off_vals[i]);
        }
        Wr32(rsc, base + wait_off, 0x7u);
        Wr32(rsc, base + en_off, 0x7u);
        Wr32(rsc, base + ctrl_off, 0x00010000u);
        Wr32(rsc, base + ctrl_off, 0x01010000u);

        const ULONGLONG wr_deadline = KeQueryInterruptTime() + 1000000ULL;
        while (KeQueryInterruptTime() < wr_deadline) {
            BOOLEAN wr_done = TRUE;
            for (ULONG i = 0; i < 3u; i++) {
                if ((Rd32(rsc, base + msg_off + 12u + i * stride) & 0x00010100u) != 0x00010100u) {
                    wr_done = FALSE;
                    break;
                }
            }
            if (wr_done && Rd32(rsc, base + state_off) != 0u) break;
            SleepUs(100u);
        }
        Wr32(rsc, base + ctrl_off, 0x00010000u);
        Wr32(rsc, base + ctrl_off, 0u);
        Wr32(rsc, base + en_off, 0u);
        Wr32(rsc, base + wait_off, 0u);
        Wr32(rsc, 0x0D08u, 1u << slot);
        (VOID)PollReg(rsc, 0x0D04u, 1u << slot, 0u, 10000u);
    }

    Wr32(rsc, 0x0D00u, saved_irq);
    (VOID)PlatformLockRelease(&guard);
}

static NTSTATUS VcmEnsureCciReady(ULONG lens_id, ULONG cci_idx, VCM_STANDALONE_POWER *pwr) {
    RtlZeroMemory(pwr, sizeof(*pwr));

    /* Always ref-count TopPower + vote VCM rails so standalone and in-stream calls both have power & CCI clocks */
    NTSTATUS st = DadaIspTopPowerAcquire();
    if (!NT_SUCCESS(st)) return st;
    pwr->Acquired = TRUE;

    PUCHAR db = MapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    PUCHAR rsc = MapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    PUCHAR tlmm = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    if (db && rsc) {
        BOOLEAN c0 = FALSE, c1 = FALSE, c2 = FALSE;
        (VOID)VcmRpmhEnableRail(db, rsc, "bobb2", 3296u, &c0);
        (VOID)VcmRpmhEnableRail(db, rsc, "ldob10", 1800u, &c1);
        if (lens_id == DADA_LENS_WIDE) {
            (VOID)VcmRpmhEnableRail(db, rsc, "ldob2", 3304u, &c2);
        } else if (lens_id == DADA_LENS_TELE3X) {
            (VOID)VcmRpmhEnableRail(db, rsc, "ldom7", 3104u, &c2);
        }
        if (c0 || c1 || c2) {
            SleepUs(5000u);
        }
    }
    if (tlmm) {
        pwr->SdaGpio = (cci_idx == 0u) ? 115u : 117u;
        pwr->SclGpio = (cci_idx == 0u) ? 116u : 118u;
        pwr->SavedSdaCtl = Rd32(tlmm, pwr->SdaGpio * 0x1000u);
        pwr->SavedSclCtl = Rd32(tlmm, pwr->SclGpio * 0x1000u);
        if ((pwr->SavedSdaCtl & 0x3Cu) != 0x04u || (pwr->SavedSclCtl & 0x3Cu) != 0x04u) {
            pwr->PinsSaved = TRUE;
            ULONG c0 = (pwr->SavedSdaCtl & ~0x3FFu) | 0x004u;
            ULONG c1 = (pwr->SavedSclCtl & ~0x3FFu) | 0x004u;
            if (pwr->SavedSdaCtl & (1u << 11)) c0 |= (1u << 12);
            if (pwr->SavedSclCtl & (1u << 11)) c1 |= (1u << 12);
            Wr32(tlmm, pwr->SdaGpio * 0x1000u, c0);
            Wr32(tlmm, pwr->SclGpio * 0x1000u, c1);
            SleepUs(500u);
        }
    }
    if (tlmm) MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
    if (rsc)  MmUnmapIoSpace(rsc, DADA_RSC_DRV2_SIZE);
    if (db)   MmUnmapIoSpace(db, DADA_CMD_DB_SIZE);

    if (!IsCciClockReady(cci_idx)) {
        if (pwr->PinsSaved) {
            PUCHAR t2 = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
            if (t2) {
                Wr32(t2, pwr->SdaGpio * 0x1000u, pwr->SavedSdaCtl);
                Wr32(t2, pwr->SclGpio * 0x1000u, pwr->SavedSclCtl);
                MmUnmapIoSpace(t2, DADA_TLMM_SIZE);
            }
            pwr->PinsSaved = FALSE;
        }
        DadaIspTopPowerRelease();
        pwr->Acquired = FALSE;
        return STATUS_DEVICE_NOT_READY;
    }
    return STATUS_SUCCESS;
}

static VOID VcmReleaseCciPower(VCM_STANDALONE_POWER *pwr) {
    if (!pwr || !pwr->Acquired) return;
    if (pwr->PinsSaved) {
        PUCHAR tlmm = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
        if (tlmm) {
            Wr32(tlmm, pwr->SdaGpio * 0x1000u, pwr->SavedSdaCtl);
            Wr32(tlmm, pwr->SclGpio * 0x1000u, pwr->SavedSclCtl);
            MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
        }
        pwr->PinsSaved = FALSE;
    }
    DadaIspTopPowerRelease();
    pwr->Acquired = FALSE;
}

/* ---- Qualcomm CCI Master Helper (Supports M0 on CCI1 and M1 on CCI0) ---- */
static VOID CciGetMasterGeometry(ULONG master, ULONG *mbase, ULONG *qbase, ULONG *qtrig,
                                 ULONG *rd_done, ULONG *wr_done, ULONG *err_mask, ULONG *halt_ack) {
    if (master == CCI_MASTER_0) {
        *mbase = 0x100u;
        *qbase = 0x300u;
        *qtrig = 1u;
        *rd_done = CCI_IRQ_M0_RD_DONE;
        *wr_done = CCI_IRQ_M0_Q0_REPORT;
        *err_mask = CCI_IRQ_M0_ERR_MASK;
        *halt_ack = CCI_IRQ_M0_HALT_ACK;
    } else {
        *mbase = 0x200u;
        *qbase = 0x500u;
        *qtrig = 4u;
        *rd_done = CCI_IRQ_M1_RD_DONE;
        *wr_done = CCI_IRQ_M1_Q0_REPORT;
        *err_mask = CCI_IRQ_M1_ERR_MASK;
        *halt_ack = CCI_IRQ_M1_HALT_ACK;
    }
}

static VOID CciConfigureTiming(PUCHAR cci, ULONG mbase) {
    /* Fast+ (1 MHz) / Fast timing matching icp_pas.c & qcom-cam/cci.c */
    Wr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
    Wr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
    Wr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
    Wr32(cci, mbase + 0x0Cu, 0x3Eu);
    Wr32(cci, mbase + 0x10u, 0x63u);
}

static NTSTATUS CciRecoverMaster(PUCHAR cci, ULONG master) {
    ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
    CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);

    Wr32(cci, CCI_HALT_REQ_OFF, (master == CCI_MASTER_0) ? 1u : 2u);
    (VOID)PollReg(cci, CCI_IRQ_STATUS_0_OFF, halt_ack, halt_ack, 20000u);
    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, halt_ack | CCI_IRQ_RST_DONE_ACK);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
    Wr32(cci, CCI_RESET_CMD_OFF, (master == CCI_MASTER_0) ? 0x3F1u : 0x3F001u);
    NTSTATUS st = PollReg(cci, CCI_IRQ_STATUS_0_OFF, CCI_IRQ_RST_DONE_ACK, CCI_IRQ_RST_DONE_ACK, 20000u);
    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, err_mask | rd_done | wr_done | CCI_IRQ_RST_DONE_ACK);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
    Wr32(cci, CCI_HALT_REQ_OFF, 0u);
    CciConfigureTiming(cci, mbase);
    return st;
}

static NTSTATUS CciInitMasterFresh(PUCHAR cci, ULONG master) {
    ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
    CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);

    /* Match working SbCciInit: reset directly WITHOUT CCI_HALT_REQ on fresh power-up */
    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, CCI_IRQ_RST_DONE_ACK);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
    Wr32(cci, CCI_RESET_CMD_OFF, (master == CCI_MASTER_0) ? 0x3F1u : 0x3F001u);
    NTSTATUS st = PollReg(cci, CCI_IRQ_STATUS_0_OFF, CCI_IRQ_RST_DONE_ACK, CCI_IRQ_RST_DONE_ACK, 20000u);
    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, err_mask | rd_done | wr_done | CCI_IRQ_RST_DONE_ACK);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
    CciConfigureTiming(cci, mbase);
    return st;
}

static NTSTATUS CciEnsureMasterReady(PUCHAR cci, ULONG master, ULONG *out_ver) {
    ULONG ver = Rd32(cci, CCI_HW_VERSION_OFF);
    if (out_ver) *out_ver = ver;
    if (ver < 0x10000000u || ver == MAXULONG) {
        return STATUS_DEVICE_NOT_READY;
    }

    ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
    CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);

    /* Drain/recover non-empty queue, otherwise re-init master cleanly so TLMM re-mux or prior ops never leave stale FSM state */
    if (Rd32(cci, qbase + 0x04u) != 0u) {
        (VOID)PollReg(cci, qbase + 0x04u, MAXULONG, 0u, 5000u);
        if (Rd32(cci, qbase + 0x04u) != 0u) {
            return CciRecoverMaster(cci, master);
        }
    }
    return CciInitMasterFresh(cci, master);
}

static NTSTATUS CciWriteReg(PUCHAR cci, ULONG master, UCHAR slave7,
                            USHORT reg_addr, UCHAR addr_bytes,
                            const UCHAR *data, ULONG data_bytes,
                            ULONG *out_irq) {
    if (!cci || slave7 > 0x7Fu || !data || data_bytes == 0u || data_bytes > 8u ||
        (addr_bytes != 1u && addr_bytes != 2u)) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
    CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);

    if (Rd32(cci, qbase + 0x04u) != 0u) {
        return STATUS_DEVICE_BUSY;
    }

    UCHAR payload[12];
    RtlZeroMemory(payload, sizeof(payload));
    payload[0] = (UCHAR)(9u | ((addr_bytes + data_bytes) << 4)); /* CCI_I2C_WRITE_CMD */
    if (addr_bytes == 2u) {
        payload[1] = (UCHAR)(reg_addr >> 8);
        payload[2] = (UCHAR)(reg_addr & 0xFFu);
    } else {
        payload[1] = (UCHAR)(reg_addr & 0xFFu);
    }
    RtlCopyMemory(payload + 1u + addr_bytes, data, data_bytes);

    const ULONG total_bytes = 1u + addr_bytes + data_bytes;
    const ULONG data_words = (total_bytes + 3u) / 4u;
    ULONG words[8];
    RtlZeroMemory(words, sizeof(words));
    words[0] = 6u; /* LOCK */
    words[1] = 1u | ((ULONG)slave7 << 4) | (3u << 16); /* SET_PARAM: Fast+ */
    RtlCopyMemory(&words[2], payload, data_words * 4u);
    words[2u + data_words] = 7u;     /* UNLOCK */
    words[3u + data_words] = 0x308u; /* REPORT */
    const ULONG wcnt = 4u + data_words;

    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, err_mask | wr_done | rd_done);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);

    for (ULONG i = 0; i < wcnt; i++) {
        Wr32(cci, qbase + 0x10u, words[i]);
    }
    if (Rd32(cci, qbase + 0x04u) != wcnt) {
        (VOID)CciRecoverMaster(cci, master);
        return STATUS_IO_DEVICE_ERROR;
    }
    Wr32(cci, qbase + 0x00u, wcnt);
    Wr32(cci, CCI_QUEUE_START_OFF, qtrig);

    const ULONGLONG deadline = KeQueryInterruptTime() + 250000ULL; /* 25 ms */
    for (;;) {
        ULONG irq = Rd32(cci, CCI_IRQ_STATUS_0_OFF);
        if (out_irq) *out_irq = irq;
        if (irq & err_mask) {
            ULONG nack_mask = (master == CCI_MASTER_0) ? 0x18000000u : 0x60000000u;
            (VOID)CciRecoverMaster(cci, master);
            return (irq & nack_mask) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & wr_done) {
            Wr32(cci, CCI_IRQ_CLEAR_0_OFF, irq & (err_mask | wr_done | rd_done));
            Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
            return STATUS_SUCCESS;
        }
        if (KeQueryInterruptTime() >= deadline) {
            (VOID)CciRecoverMaster(cci, master);
            return STATUS_IO_TIMEOUT;
        }
        KeStallExecutionProcessor(20u);
    }
}

static NTSTATUS CciReadReg(PUCHAR cci, ULONG master, UCHAR slave7,
                           USHORT reg_addr, UCHAR addr_bytes,
                           UCHAR *out_buf, ULONG read_bytes,
                           ULONG *out_irq) {
    if (!cci || slave7 > 0x7Fu || !out_buf || read_bytes == 0u || read_bytes > 16u ||
        (addr_bytes != 1u && addr_bytes != 2u)) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
    CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);

    if (Rd32(cci, qbase + 0x04u) != 0u) {
        return STATUS_DEVICE_BUSY;
    }

    /* Drain stale RX FIFO entries */
    ULONG lvl = Rd32(cci, mbase + 0x1Cu);
    if (lvl <= 16u) {
        while (lvl--) (VOID)Rd32(cci, mbase + 0x18u);
    }

    ULONG words[5];
    words[0] = 6u; /* LOCK */
    words[1] = 1u | ((ULONG)slave7 << 4) | (3u << 16);
    if (addr_bytes == 2u) {
        words[2] = 0x2Bu | ((ULONG)(reg_addr >> 8) << 8) | ((ULONG)(reg_addr & 0xFFu) << 16);
    } else {
        words[2] = 0x1Bu | ((ULONG)(reg_addr & 0xFFu) << 8);
    }
    words[3] = 10u | (read_bytes << 4); /* I2C_READ */
    words[4] = 7u; /* UNLOCK */

    Wr32(cci, CCI_IRQ_CLEAR_0_OFF, err_mask | wr_done | rd_done);
    Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);

    for (ULONG i = 0; i < 5u; i++) {
        Wr32(cci, qbase + 0x10u, words[i]);
    }
    Wr32(cci, qbase + 0x00u, 5u);
    Wr32(cci, CCI_QUEUE_START_OFF, qtrig);

    const ULONGLONG deadline = KeQueryInterruptTime() + 250000ULL;
    for (;;) {
        ULONG irq = Rd32(cci, CCI_IRQ_STATUS_0_OFF);
        if (out_irq) *out_irq = irq;
        if (irq & err_mask) {
            ULONG nack_mask = (master == CCI_MASTER_0) ? 0x18000000u : 0x60000000u;
            (VOID)CciRecoverMaster(cci, master);
            return (irq & nack_mask) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & rd_done) {
            Wr32(cci, CCI_IRQ_CLEAR_0_OFF, irq & (err_mask | wr_done | rd_done));
            Wr32(cci, CCI_IRQ_GLOBAL_CLEAR_0_OFF, 1u);
            break;
        }
        if (KeQueryInterruptTime() >= deadline) {
            (VOID)CciRecoverMaster(cci, master);
            return STATUS_IO_TIMEOUT;
        }
        KeStallExecutionProcessor(20u);
    }

    ULONG rx_words = Rd32(cci, mbase + 0x1Cu);
    if (rx_words == 0u || rx_words > 16u) {
        return STATUS_DATA_ERROR;
    }

    ULONG off = 0u;
    for (ULONG i = 0; i < rx_words; i++) {
        ULONG w = Rd32(cci, mbase + 0x18u);
        for (ULONG j = 0; j < 4u; j++) {
            if (i == 0u && j == 0u) continue; /* First byte in CCI RX word 0 is status/len echo */
            if (off < read_bytes) {
                out_buf[off++] = (UCHAR)(w >> (8u * j));
            }
        }
    }
    return (off == read_bytes) ? STATUS_SUCCESS : STATUS_DATA_ERROR;
}

/* ---- Optional Firmware Blob Reader (C:\ProgramData\Dada\Isp\...) ---- */
static NTSTATUS ReadOptionalBlob(const WCHAR *nt_path, PUCHAR *out_buf, ULONG *out_size, ULONG max_bytes) {
    *out_buf = NULL;
    *out_size = 0u;

    UNICODE_STRING u;
    RtlInitUnicodeString(&u, nt_path);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb = { 0 };
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 ||
        fsi.EndOfFile.QuadPart > (LONGLONG)max_bytes) {
        ZwClose(h);
        return !NT_SUCCESS(st) ? st : STATUS_INVALID_IMAGE_FORMAT;
    }

    ULONG sz = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, 'fIsD');
    if (!buf) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER off = { 0 };
    st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, sz, &off, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st) || iosb.Information != sz) {
        ExFreePoolWithTag(buf, 'fIsD');
        return NT_SUCCESS(st) ? STATUS_DATA_ERROR : st;
    }

    *out_buf = buf;
    *out_size = sz;
    return STATUS_SUCCESS;
}

/* ---- VCM Implementation (AK7316 Wide, GT9764V Tele 3x, No-op Ultra/Front) ---- */
static BOOLEAN GetVcmGeometry(ULONG lens_id, ULONG *out_model, ULONG *out_cci_idx,
                              ULONGLONG *out_cci_pa, ULONG *out_master, ULONG *out_max_dac) {
    switch (lens_id) {
    case DADA_LENS_WIDE:
        *out_model = DADA_VCM_AK7316;
        *out_cci_idx = 0u;
        *out_cci_pa = DADA_CCI0_PHYS;
        *out_master = CCI_MASTER_1;
        *out_max_dac = AK7316_DAC_MAX;
        return TRUE;
    case DADA_LENS_TELE3X:
        *out_model = DADA_VCM_GT9764V;
        *out_cci_idx = 1u;
        *out_cci_pa = DADA_CCI1_PHYS;
        *out_master = CCI_MASTER_0;
        *out_max_dac = GT9764V_DAC_MAX;
        return TRUE;
    default:
        return FALSE;
    }
}

static NTSTATUS VcmWriteDacLocked(PUCHAR cci, ULONG model, ULONG master, ULONG dac_pos, ULONG *out_irq) {
    if (model == DADA_VCM_AK7316) {
        const ULONG clamped = (dac_pos > AK7316_DAC_MAX) ? AK7316_DAC_MAX : dac_pos;
        const ULONG shifted = clamped << 4;
        const UCHAR bytes[2] = { (UCHAR)((shifted >> 8) & 0xFFu), (UCHAR)(shifted & 0xFFu) };
        return CciWriteReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_POS_MSB, 1u, bytes, 2u, out_irq);
    }
    if (model == DADA_VCM_GT9764V) {
        const ULONG clamped = (dac_pos > GT9764V_DAC_MAX) ? GT9764V_DAC_MAX : dac_pos;
        const UCHAR bytes[2] = { (UCHAR)((clamped >> 8) & 0x03u), (UCHAR)(clamped & 0xFFu) };
        return CciWriteReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_MSB, 1u, bytes, 2u, out_irq);
    }
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS Ak7316ReadRaw2Locked(PUCHAR cci, ULONG master, UCHAR reg_msb, USHORT *out_raw, ULONG *out_irq) {
    UCHAR bytes[2] = { 0u, 0u };
    NTSTATUS st = CciReadReg(cci, master, VCM_SLAVE7_ADDR, reg_msb, 1u, bytes, 2u, out_irq);
    if (NT_SUCCESS(st) && out_raw) {
        *out_raw = (USHORT)(((USHORT)bytes[0] << 8) | (USHORT)bytes[1]);
    }
    return st;
}

static NTSTATUS Ak7316SilentWakeLocked(PUCHAR cci, ULONG master, DADA_VCM_STATUS *v) {
    /*
     * Deterministic Zero-Click AK7316 Pre-Energize Hall Lock (r74):
     * - After 0x02=0x00 (Active), AK7316's Hall ADC settles by t=3.0ms while its H-bridge coil
     *   driver stays off until t~5-6ms.
     * - CRITICAL: Never use an OS scheduler sleep (VcmHighResSleepUs) during the 0..5ms window,
     *   because even 2.5ms of preemption jitter lets the H-bridge turn on BEFORE 0x00/0x01 is
     *   locked to the Hall position (causing a loud ballistic slam!).
     * - Instead, pre-fill 0x00/0x01 with gAk7316RestDac, hardware-stall with KeQueryPerformanceCounter
     *   + KeStallExecutionProcessor for an exact 3.00ms, read 0x84/0x85, and latch 0x00/0x01 to
     *   clamp(hdac, 32, 4064) by t~3.2ms (guaranteed >=2ms BEFORE H-bridge energize!).
     */
    UCHAR mode_active = AK7316_MODE_ACTIVE;
    UCHAR reg02_por = 0xFFu, chip_id = 0u;
    USHORT h3ms = 0x00FFu, h8ms = 0x00FFu, dac8ms = 0x00FFu;
    ULONG locked_dac = (gAk7316RestDac <= AK7316_DAC_MAX) ? gAk7316RestDac : 2016u;
    ULONG dt_lock_us = 0u;

    (VOID)CciReadReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_CONT, 1u, &reg02_por, 1u, &v->CciIrq);
    (VOID)CciReadReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_WHOAMI, 1u, &chip_id, 1u, &v->CciIrq);

    LARGE_INTEGER freq = { 0 };
    LARGE_INTEGER t0 = KeQueryPerformanceCounter(&freq);
    NTSTATUS active_st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_CONT, 1u, &mode_active, 1u, &v->CciIrq);
    NTSTATUS dac_st = STATUS_UNSUCCESSFUL;
    if (NT_SUCCESS(active_st)) {
        /* Immediately clear POR 0x00FF (DAC 15) to last known gravity rest DAC */
        dac_st = VcmWriteDacLocked(cci, DADA_VCM_AK7316, master, locked_dac, &v->CciIrq);
        if (!NT_SUCCESS(dac_st)) {
            KeStallExecutionProcessor(50u);
            dac_st = VcmWriteDacLocked(cci, DADA_VCM_AK7316, master, locked_dac, &v->CciIrq);
        }

        /* Exact 3.00ms hardware stall in WDK-compliant 50us slices (zero scheduler jitter, < 5ms H-bridge turn-on) */
        for (ULONG i = 0u; i < 120u; i++) {
            LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
            ULONGLONG elapsed_us = (freq.QuadPart > 0)
                                       ? (ULONGLONG)(((now.QuadPart - t0.QuadPart) * 1000000LL) / freq.QuadPart)
                                       : ((ULONGLONG)i * 50ULL);
            if (elapsed_us >= 3000ULL) break;
            KeStallExecutionProcessor(50u);
        }

        NTSTATUS hall_st = Ak7316ReadRaw2Locked(cci, master, AK7316_REG_HALL_MSB, &h3ms, &v->CciIrq);
        if (NT_SUCCESS(hall_st) && h3ms != 0x00FFu) {
            ULONG hdac = (ULONG)(h3ms >> 4);
            if (hdac < 32u) hdac = 32u;
            if (hdac > 4064u) hdac = 4064u;
            locked_dac = hdac;
            dac_st = VcmWriteDacLocked(cci, DADA_VCM_AK7316, master, locked_dac, &v->CciIrq);
        }
        {
            LARGE_INTEGER tlock = KeQueryPerformanceCounter(NULL);
            if (freq.QuadPart > 0) {
                dt_lock_us = (ULONG)(((tlock.QuadPart - t0.QuadPart) * 1000000LL) / freq.QuadPart);
            }
        }

        /* Wait 5 ms for H-bridge soft-start to settle gently at locked_dac before ramping */
        VcmHighResSleepUs(5000u);
        (VOID)Ak7316ReadRaw2Locked(cci, master, AK7316_REG_HALL_MSB, &h8ms, &v->CciIrq);
        (VOID)Ak7316ReadRaw2Locked(cci, master, AK7316_REG_POS_MSB, &dac8ms, &v->CciIrq);

        v->CurrentDac = locked_dac;
        gAk7316RestDac = locked_dac;
    }

    CHAR diag[256];
    if (NT_SUCCESS(RtlStringCbPrintfA(
            diag, sizeof(diag),
            "r74 r02=0x%02X id=0x%02X dt=%uus h3ms=0x%04X(%u) lock=%u h8ms=0x%04X(%u) dac8ms=0x%04X(%u)\r\n",
            (ULONG)reg02_por, (ULONG)chip_id, dt_lock_us, (ULONG)h3ms, (ULONG)(h3ms >> 4),
            locked_dac, (ULONG)h8ms, (ULONG)(h8ms >> 4), (ULONG)dac8ms, (ULONG)(dac8ms >> 4)))) {
        WriteVcmDiagFile(diag);
    }

    return NT_SUCCESS(active_st) ? dac_st : active_st;
}

static NTSTATUS Ak7316RampDacLocked(PUCHAR cci, ULONG master, DADA_VCM_STATUS *v, ULONG target_dac, BOOLEAN ultra_gentle) {
    UNREFERENCED_PARAMETER(ultra_gentle);
    const ULONG clamped = (target_dac > AK7316_DAC_MAX) ? AK7316_DAC_MAX : target_dac;
    ULONG cur = (v->CurrentDac <= AK7316_DAC_MAX) ? v->CurrentDac : gAk7316RestDac;
    if (cur == clamped) {
        return VcmWriteDacLocked(cci, DADA_VCM_AK7316, master, clamped, &v->CciIrq);
    }
    /* Always micro-step smoothly at 20 DAC / 1.0 ms (20,000 DAC/s) so the heavy OVX9100 lens
     * never excites mechanical resonance or clicks on large or small AF/park moves. */
    const ULONG step_dac = 20u;
    const ULONG step_us  = 1000u;

    NTSTATUS st = STATUS_SUCCESS;
    for (ULONG s = 0u; s < 256u && cur != clamped && NT_SUCCESS(st); s++) {
        if (clamped > cur) {
            cur = (clamped - cur > step_dac) ? (cur + step_dac) : clamped;
        } else {
            cur = (cur - clamped > step_dac) ? (cur - step_dac) : clamped;
        }
        st = VcmWriteDacLocked(cci, DADA_VCM_AK7316, master, cur, &v->CciIrq);
        if (NT_SUCCESS(st)) {
            v->CurrentDac = cur;
            if (cur != clamped) {
                VcmHighResSleepUs(step_us);
            }
        }
    }
    return st;
}

static NTSTATUS Gt9764vInitLocked(PUCHAR cci, ULONG master, DADA_VCM_STATUS *v, BOOLEAN probe_info) {
    /* Silent bi-directional GT9764V init:
     *   0x02 = 0x00 (exit power-down at POR neutral 512, 5 ms)
     *   0x02 = 0x02 (enable AAC ringing control, 1 ms)
     *   0x06 = 0x40 (AAC3 mode, 2 ms)
     * Do NOT write proprietary 0x0B/0x07 overrides or slam straight to DAC 64/0! */
    NTSTATUS st = STATUS_SUCCESS;
    if (probe_info) {
        UCHAR info_byte = 0u;
        st = CciReadReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_IC_INFO, 1u, &info_byte, 1u, &v->CciIrq);
    }
    if (NT_SUCCESS(st)) {
        UCHAR mode_active = GT9764V_MODE_ACTIVE;
        st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_CONT, 1u, &mode_active, 1u, &v->CciIrq);
    }
    if (NT_SUCCESS(st)) {
        VcmHighResSleepUs(5000u);
        UCHAR ctrl_ring = GT9764V_MODE_RING_CTRL;
        st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_CONT, 1u, &ctrl_ring, 1u, &v->CciIrq);
    }
    if (NT_SUCCESS(st)) {
        VcmHighResSleepUs(1000u);
        UCHAR aac_cfg = GT9764V_AAC_MODE_AAC3;
        st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_AAC_MODE, 1u, &aac_cfg, 1u, &v->CciIrq);
    }
    if (NT_SUCCESS(st)) {
        VcmHighResSleepUs(2000u);
        v->CurrentDac = GT9764V_REST_DAC;
    }
    return st;
}

static NTSTATUS Gt9764vRampDacLocked(PUCHAR cci, ULONG master, DADA_VCM_STATUS *v, ULONG target_dac) {
    /* Soft-ramp GT9764V in 24-DAC / 1.0ms micro-steps so the floating Tele 3x lens never slams
     * audibly on init, coarse AF steps, CAF re-trigger jumps, or close-time park! */
    const ULONG clamped = (target_dac > GT9764V_DAC_MAX) ? GT9764V_DAC_MAX : target_dac;
    ULONG cur = (v->CurrentDac <= GT9764V_DAC_MAX) ? v->CurrentDac : GT9764V_REST_DAC;
    if (cur == clamped) {
        return VcmWriteDacLocked(cci, DADA_VCM_GT9764V, master, clamped, &v->CciIrq);
    }
    const ULONG step_dac = 24u;
    const ULONG step_us  = 1000u;

    NTSTATUS st = STATUS_SUCCESS;
    for (ULONG s = 0u; s < 64u && cur != clamped && NT_SUCCESS(st); s++) {
        if (clamped > cur) {
            cur = (clamped - cur > step_dac) ? (cur + step_dac) : clamped;
        } else {
            cur = (cur - clamped > step_dac) ? (cur - step_dac) : clamped;
        }
        st = VcmWriteDacLocked(cci, DADA_VCM_GT9764V, master, cur, &v->CciIrq);
        if (NT_SUCCESS(st)) {
            v->CurrentDac = cur;
            if (cur != clamped) {
                VcmHighResSleepUs(step_us);
            }
        }
    }
    return st;
}

NTSTATUS DadaVcmProbeAndInit(_In_ ULONG lens_id, _Out_opt_ DADA_VCM_STATUS *out_status) {
    if (lens_id >= DADA_LENS_COUNT) {
        if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
        return STATUS_INVALID_PARAMETER;
    }

    ULONG model = DADA_VCM_NONE, cci_idx = 0u, master = 0u, max_dac = 0u;
    ULONGLONG cci_pa = 0ULL;
    if (!GetVcmGeometry(lens_id, &model, &cci_idx, &cci_pa, &master, &max_dac)) {
        if (out_status) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            out_status->LensId = lens_id;
            out_status->Model = DADA_VCM_NONE;
            out_status->Supported = 0u;
            out_status->NtStatus = STATUS_NOT_SUPPORTED;
        }
        return STATUS_NOT_SUPPORTED;
    }

    NTSTATUS lock_st = AcquireBusLock(cci_idx);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    DADA_VCM_STATUS *v = &gVcmStatus[lens_id];
    RtlZeroMemory(v, sizeof(*v));
    v->LensId = lens_id;
    v->Model = model;
    v->Supported = 1u;
    v->SlaveAddress7Bit = VCM_SLAVE7_ADDR;
    v->MinDac = 0u;
    v->MaxDac = max_dac;

    VCM_STANDALONE_POWER pwr;
    NTSTATUS pwr_st = VcmEnsureCciReady(lens_id, cci_idx, &pwr);
    if (!NT_SUCCESS(pwr_st)) {
        v->NtStatus = pwr_st;
        if (out_status) *out_status = *v;
        ReleaseBusLock(cci_idx);
        return v->NtStatus;
    }

    PUCHAR cci = MapMmio(cci_pa, DADA_CCI0_SIZE, FALSE);
    if (!cci) {
        VcmReleaseCciPower(&pwr);
        v->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = *v;
        ReleaseBusLock(cci_idx);
        return v->NtStatus;
    }

    NTSTATUS st = CciEnsureMasterReady(cci, master, &v->CciVersion);
    if (NT_SUCCESS(st)) {
        if (model == DADA_VCM_AK7316) {
            st = Ak7316SilentWakeLocked(cci, master, v);
        } else {
            st = Gt9764vInitLocked(cci, master, v, TRUE);
        }
    }

    v->Initialized = NT_SUCCESS(st) ? 1u : 0u;
    v->NtStatus = st;
    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
    VcmReleaseCciPower(&pwr);
    if (out_status) *out_status = *v;
    ReleaseBusLock(cci_idx);
    return st;
}

NTSTATUS DadaVcmSetPosition(_In_ ULONG lens_id, _In_ ULONG dac_pos, _Out_opt_ DADA_VCM_STATUS *out_status) {
    if (lens_id >= DADA_LENS_COUNT) return STATUS_INVALID_PARAMETER;

    ULONG model = DADA_VCM_NONE, cci_idx = 0u, master = 0u, max_dac = 0u;
    ULONGLONG cci_pa = 0ULL;
    if (!GetVcmGeometry(lens_id, &model, &cci_idx, &cci_pa, &master, &max_dac)) {
        if (out_status) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            out_status->LensId = lens_id;
            out_status->Model = DADA_VCM_NONE;
            out_status->Supported = 0u;
            out_status->NtStatus = STATUS_NOT_SUPPORTED;
        }
        return STATUS_NOT_SUPPORTED;
    }

    NTSTATUS lock_st = AcquireBusLock(cci_idx);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    DADA_VCM_STATUS *v = &gVcmStatus[lens_id];
    v->LensId = lens_id;
    v->Model = model;
    v->Supported = 1u;
    v->SlaveAddress7Bit = VCM_SLAVE7_ADDR;
    v->MinDac = 0u;
    v->MaxDac = max_dac;

    /* Fast-path during active sensor streaming: sensor_bus already holds TopPower, VCM rails,
     * TLMM CCI pins, and active CCI master state. Avoid per-frame RPMh AMC reads and NEVER
     * reset the live CCI master mid-stream (cuts VCM move overhead from ~25ms to <0.2ms). */
    const BOOLEAN fast_streaming = (DadaSensorBusIsLensActive(lens_id) && v->Initialized != 0u) ? TRUE : FALSE;
    VCM_STANDALONE_POWER pwr;
    RtlZeroMemory(&pwr, sizeof(pwr));
    if (!fast_streaming) {
        NTSTATUS pwr_st = VcmEnsureCciReady(lens_id, cci_idx, &pwr);
        if (!NT_SUCCESS(pwr_st)) {
            v->NtStatus = pwr_st;
            if (out_status) *out_status = *v;
            ReleaseBusLock(cci_idx);
            return v->NtStatus;
        }
    }

    PUCHAR cci = MapMmio(cci_pa, DADA_CCI0_SIZE, FALSE);
    if (!cci) {
        VcmReleaseCciPower(&pwr);
        v->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = *v;
        ReleaseBusLock(cci_idx);
        return v->NtStatus;
    }

    NTSTATUS st = STATUS_SUCCESS;
    if (fast_streaming) {
        ULONG ver = Rd32(cci, CCI_HW_VERSION_OFF);
        v->CciVersion = ver;
        if (ver < 0x10000000u || ver == MAXULONG) {
            st = STATUS_DEVICE_NOT_READY;
        } else {
            ULONG mbase, qbase, qtrig, rd_done, wr_done, err_mask, halt_ack;
            CciGetMasterGeometry(master, &mbase, &qbase, &qtrig, &rd_done, &wr_done, &err_mask, &halt_ack);
            if (Rd32(cci, qbase + 0x04u) != 0u) {
                (VOID)PollReg(cci, qbase + 0x04u, MAXULONG, 0u, 5000u);
            }
        }
    } else {
        st = CciEnsureMasterReady(cci, master, &v->CciVersion);
    }
    if (NT_SUCCESS(st)) {
        const ULONG clamped = (dac_pos > max_dac) ? max_dac : dac_pos;
        if (!v->Initialized) {
            if (model == DADA_VCM_AK7316) {
                st = Ak7316SilentWakeLocked(cci, master, v);
                if (NT_SUCCESS(st)) {
                    v->Initialized = 1u;
                }
            } else {
                st = Gt9764vInitLocked(cci, master, v, FALSE);
                if (NT_SUCCESS(st)) {
                    v->Initialized = 1u;
                }
            }
        }
        if (NT_SUCCESS(st)) {
            if (model == DADA_VCM_AK7316) {
                st = Ak7316RampDacLocked(cci, master, v, clamped, !fast_streaming);
            } else {
                st = Gt9764vRampDacLocked(cci, master, v, clamped);
            }
        }
    }

    v->NtStatus = st;
    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
    VcmReleaseCciPower(&pwr);
    if (out_status) *out_status = *v;
    ReleaseBusLock(cci_idx);
    return st;
}

NTSTATUS DadaVcmParkAndStandby(_In_ ULONG lens_id) {
    if (lens_id >= DADA_LENS_COUNT) return STATUS_INVALID_PARAMETER;

    ULONG model = DADA_VCM_NONE, cci_idx = 0u, master = 0u, max_dac = 0u;
    ULONGLONG cci_pa = 0ULL;
    if (!GetVcmGeometry(lens_id, &model, &cci_idx, &cci_pa, &master, &max_dac)) {
        return STATUS_NOT_SUPPORTED;
    }

    NTSTATUS lock_st = AcquireBusLock(cci_idx);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    DADA_VCM_STATUS *v = &gVcmStatus[lens_id];
    v->LensId = lens_id;
    v->Model = model;
    v->Supported = 1u;
    v->SlaveAddress7Bit = VCM_SLAVE7_ADDR;
    v->MinDac = 0u;
    v->MaxDac = max_dac;
    if (!v->Initialized) {
        v->NtStatus = STATUS_SUCCESS;
        ReleaseBusLock(cci_idx);
        return STATUS_SUCCESS;
    }

    VCM_STANDALONE_POWER pwr;
    NTSTATUS pwr_st = VcmEnsureCciReady(lens_id, cci_idx, &pwr);
    if (!NT_SUCCESS(pwr_st)) {
        v->Initialized = 0u;
        v->NtStatus = pwr_st;
        ReleaseBusLock(cci_idx);
        return pwr_st;
    }

    PUCHAR cci = MapMmio(cci_pa, DADA_CCI0_SIZE, FALSE);
    if (!cci) {
        VcmReleaseCciPower(&pwr);
        ReleaseBusLock(cci_idx);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    NTSTATUS st = CciEnsureMasterReady(cci, master, &v->CciVersion);
    if (NT_SUCCESS(st)) {
        if (model == DADA_VCM_AK7316) {
            /* Return softly to the exact physical gravity resting position measured at open
             * (gAk7316RestDac), then release coil via Sleep (0x20) -> Standby (0x40). */
            const ULONG rest_dac = (gAk7316RestDac <= AK7316_DAC_MAX) ? gAk7316RestDac : 2016u;
            (VOID)Ak7316RampDacLocked(cci, master, v, rest_dac, TRUE);
            VcmHighResSleepUs(3000u);
            UCHAR sleep_mode = AK7316_MODE_SLEEP;
            (VOID)CciWriteReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_CONT, 1u, &sleep_mode, 1u, &v->CciIrq);
            VcmHighResSleepUs(2000u);
            UCHAR standby = AK7316_MODE_STANDBY;
            st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, AK7316_REG_CONT, 1u, &standby, 1u, &v->CciIrq);
        } else {
            /* GT9764V (bi-directional VCM): zero-current mid-spring rest is DAC 512!
             * Soft-ramp back to 512 before PowerDown so the lens never snaps back on power cut. */
            (VOID)Gt9764vRampDacLocked(cci, master, v, GT9764V_REST_DAC);
            VcmHighResSleepUs(3000u);
            UCHAR standby = GT9764V_MODE_POWERDOWN;
            st = CciWriteReg(cci, master, VCM_SLAVE7_ADDR, GT9764V_REG_CONT, 1u, &standby, 1u, &v->CciIrq);
        }
    }

    v->CurrentDac = (model == DADA_VCM_AK7316) ? gAk7316RestDac : GT9764V_REST_DAC;
    v->Initialized = 0u;
    v->NtStatus = st;
    MmUnmapIoSpace(cci, DADA_CCI0_SIZE);
    VcmReleaseCciPower(&pwr);
    ReleaseBusLock(cci_idx);
    return st;
}

VOID DadaVcmGetStatus(_In_ ULONG lens_id, _Out_ DADA_VCM_STATUS *out_status) {
    if (!out_status) return;
    RtlZeroMemory(out_status, sizeof(*out_status));
    if (lens_id >= DADA_LENS_COUNT) {
        out_status->NtStatus = STATUS_INVALID_PARAMETER;
        return;
    }
    ULONG model = DADA_VCM_NONE, cci_idx = 0u, master = 0u, max_dac = 0u;
    ULONGLONG cci_pa = 0ULL;
    if (!GetVcmGeometry(lens_id, &model, &cci_idx, &cci_pa, &master, &max_dac)) {
        out_status->LensId = lens_id;
        out_status->Model = DADA_VCM_NONE;
        out_status->Supported = 0u;
        out_status->NtStatus = STATUS_NOT_SUPPORTED;
        return;
    }
    NTSTATUS lock_st = AcquireBusLock(cci_idx);
    if (!NT_SUCCESS(lock_st)) {
        out_status->LensId = lens_id;
        out_status->NtStatus = lock_st;
        return;
    }
    if (gVcmStatus[lens_id].Model == DADA_VCM_NONE) {
        gVcmStatus[lens_id].LensId = lens_id;
        gVcmStatus[lens_id].Model = model;
        gVcmStatus[lens_id].Supported = 1u;
        gVcmStatus[lens_id].SlaveAddress7Bit = VCM_SLAVE7_ADDR;
        gVcmStatus[lens_id].MinDac = 0u;
        gVcmStatus[lens_id].MaxDac = max_dac;
    }
    *out_status = gVcmStatus[lens_id];
    ReleaseBusLock(cci_idx);
}

/* ---- OIS Implementation (Wide AK7323 SSC boundary + Tele 3x BU24619 Apps-direct) ---- */
static VOID OisSetTlmmGpioFunc(PUCHAR tlmm, ULONG gpio, ULONG low10) {
    ULONG orig = Rd32(tlmm, gpio * 0x1000u);
    ULONG ctl  = (orig & ~0x3FFu) | (low10 & 0x3FFu);
    if (orig & (1u << 11)) ctl |= (1u << 12);
    Wr32(tlmm, gpio * 0x1000u, ctl);
}

static VOID OisEnsureTelePowerAndClocks(VOID) {
    /*
     * Coordinate Tele 3x rails cleanly with sensor_bus.c (S5KJN5):
     *  - When S5KJN5 is already streaming (DadaIspStreamOpen calls DadaSensorStreamStartMode
     *    before DadaOisInit), all rails/GPIOs/MCLK3 are already active in stock order; do NOT
     *    toggle RESET or claim standalone ownership.
     *  - When invoked standalone (no active Tele sensor stream), follow exact stock s5kjn5_tele3x_i
     *    power-up order after VcmEnsureCciReady's BOB->VIO->VAF:
     *      VANA (GPIO 129, 1ms) -> VDIG (ldob11 1000mV, 1ms) -> RESET=1 (GPIO 113, 1ms) -> MCLK3 (8ms)
     *    and mark gTeleOisStandaloneOwned = TRUE so DadaOisShutdown tears them down cleanly.
     */
    const BOOLEAN sensor_active = DadaSensorBusIsLensActive(DADA_LENS_TELE3X);

    PUCHAR db     = MapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    PUCHAR rsc    = MapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    PUCHAR tlmm   = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR mclkcc = MapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);

    BOOLEAN brought_up = FALSE;

    /* 1. VANA: GPIO 129 (avdd_gpio) output HIGH BEFORE VDIG (ldob11), matching stock S5KJN5 powerUpSequence */
    if (tlmm) {
        ULONG avdd_ctl = Rd32(tlmm, 129u * 0x1000u);
        ULONG avdd_io  = Rd32(tlmm, 129u * 0x1000u + 4u);
        if ((avdd_ctl & 0x3Cu) != 0u || !(avdd_ctl & (1u << 9)) || !(avdd_io & 2u)) {
            OisSetTlmmGpioFunc(tlmm, 129u, 0x203u);
            Wr32(tlmm, 129u * 0x1000u + 4u, 2u);
            SleepUs(1000u);
            brought_up = TRUE;
        }
    }

    /* 2. VDIG: ldob11 @ 1000mV (dada.dtb qcom,ois3 cam_vdig) */
    if (db && rsc) {
        BOOLEAN ldob11_changed = FALSE;
        (VOID)VcmRpmhEnableRail(db, rsc, "ldob11", 1000u, &ldob11_changed);
        if (ldob11_changed) {
            SleepUs(1000u);
            brought_up = TRUE;
        }
    }

    /* 3. RESET: GPIO 113 output HIGH (1ms) without pulsing LOW when already active */
    if (tlmm && !sensor_active) {
        ULONG rst_ctl = Rd32(tlmm, 113u * 0x1000u);
        ULONG rst_io  = Rd32(tlmm, 113u * 0x1000u + 4u);
        if ((rst_ctl & 0x3Cu) != 0u || !(rst_ctl & (1u << 9)) || !(rst_io & 2u)) {
            OisSetTlmmGpioFunc(tlmm, 113u, 0x203u);
            Wr32(tlmm, 113u * 0x1000u + 4u, 2u);
            SleepUs(1000u);
            brought_up = TRUE;
        }
    }

    /* 4. MCLK3 (19.2 MHz XO) + GPIO 92 TLMM mux (8ms settle) */
    if (tlmm) {
        if ((Rd32(tlmm, 92u * 0x1000u) & 0x3Cu) != 0x04u) {
            OisSetTlmmGpioFunc(tlmm, 92u, 0x204u);
            brought_up = TRUE;
        }
    }
    if (mclkcc) {
        ULONG cbcr = Rd32(mclkcc, 0x406Cu);
        if ((cbcr & 1u) == 0u || (cbcr & 0x80000000u) != 0u) {
            Wr32(mclkcc, 0x4058u, 1u);
            Wr32(mclkcc, 0x4054u, Rd32(mclkcc, 0x4054u) | 2u);
            Wr32(mclkcc, 0x4054u, Rd32(mclkcc, 0x4054u) | 1u);
            (VOID)PollReg(mclkcc, 0x4054u, 1u, 0u, 10000u);
            Wr32(mclkcc, 0x406Cu, cbcr | 1u);
            (VOID)PollReg(mclkcc, 0x406Cu, 0x80000000u, 0u, 10000u);
            brought_up = TRUE;
        }
    }

    if (brought_up) {
        SleepUs(8000u);
        if (!sensor_active) {
            gTeleOisStandaloneOwned = TRUE;
        }
    }

    if (mclkcc) MmUnmapIoSpace(mclkcc, DADA_CAM_MCLKCC_SIZE);
    if (tlmm)   MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
    if (rsc)    MmUnmapIoSpace(rsc, DADA_RSC_DRV2_SIZE);
    if (db)     MmUnmapIoSpace(db, DADA_CMD_DB_SIZE);
}

/* Reverse-order stock Tele power-down when OIS brought up standalone rails (no active S5KJN5 stream) */
static VOID OisReleaseStandaloneTelePowerLocked(VOID) {
    if (!gTeleOisStandaloneOwned) return;
    if (DadaSensorBusIsLensActive(DADA_LENS_TELE3X)) {
        gTeleOisStandaloneOwned = FALSE;
        return;
    }

    PUCHAR db     = MapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    PUCHAR rsc    = MapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    PUCHAR tlmm   = MapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR mclkcc = MapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);

    /* 1. MCLK3 = 0 (1ms) */
    if (mclkcc) {
        ULONG cbcr = Rd32(mclkcc, 0x406Cu);
        if (cbcr & 1u) {
            Wr32(mclkcc, 0x406Cu, cbcr & ~1u);
            (VOID)PollReg(mclkcc, 0x406Cu, 0x80000000u, 0x80000000u, 5000u);
        }
    }
    SleepUs(1000u);

    /* 2. RESET = 0 (GPIO 113, 1ms) */
    if (tlmm) {
        OisSetTlmmGpioFunc(tlmm, 113u, 0x201u);
        Wr32(tlmm, 113u * 0x1000u + 4u, 0u);
    }
    SleepUs(1000u);

    /* 3. VDIG = 0 (ldob11, 1ms) */
    if (db && rsc) {
        VcmRpmhDisableRail(db, rsc, "ldob11");
    }
    SleepUs(1000u);

    /* 4. VANA = 0 (GPIO 129, 1ms) */
    if (tlmm) {
        OisSetTlmmGpioFunc(tlmm, 129u, 0x201u);
        Wr32(tlmm, 129u * 0x1000u + 4u, 0u);
    }
    SleepUs(1000u);

    /* 5. VAF = 0 (ldom7) & 6. VIO = 0 (ldob10 only if Wide is inactive) */
    if (db && rsc) {
        VcmRpmhDisableRail(db, rsc, "ldom7");
        if (!DadaSensorBusIsLensActive(DADA_LENS_WIDE)) {
            VcmRpmhDisableRail(db, rsc, "ldob10");
            SleepUs(1000u);
        }
    }

    if (mclkcc) MmUnmapIoSpace(mclkcc, DADA_CAM_MCLKCC_SIZE);
    if (tlmm)   MmUnmapIoSpace(tlmm, DADA_TLMM_SIZE);
    if (rsc)    MmUnmapIoSpace(rsc, DADA_RSC_DRV2_SIZE);
    if (db)     MmUnmapIoSpace(db, DADA_CMD_DB_SIZE);

    gTeleOisStandaloneOwned = FALSE;
    gOisStatus[DADA_LENS_TELE3X].FwLoaded = 0u;
}

static NTSTATUS Bu24619WriteU8(PUCHAR cci, UCHAR slave7, USHORT reg_addr, UCHAR val, ULONG *out_irq) {
    return CciWriteReg(cci, CCI_MASTER_0, slave7, reg_addr, 2u, &val, 1u, out_irq);
}

static NTSTATUS Bu24619WriteU16Be(PUCHAR cci, UCHAR slave7, USHORT reg_addr, USHORT val, ULONG *out_irq) {
    const UCHAR bytes[2] = { (UCHAR)(val >> 8), (UCHAR)(val & 0xFFu) };
    return CciWriteReg(cci, CCI_MASTER_0, slave7, reg_addr, 2u, bytes, 2u, out_irq);
}

static NTSTATUS Bu24619PollU8(PUCHAR cci, UCHAR slave7, USHORT reg_addr, UCHAR expected,
                              ULONG timeout_us, ULONG *out_irq, UCHAR *out_last) {
    const ULONGLONG start = KeQueryInterruptTime();
    const ULONGLONG fast_until = start + 50000ULL; /* 5 ms fine poll to avoid 15.6 ms OS tick starvation */
    const ULONGLONG deadline = start + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        UCHAR val = 0u;
        NTSTATUS st = CciReadReg(cci, CCI_MASTER_0, slave7, reg_addr, 2u, &val, 1u, out_irq);
        if (out_last) *out_last = val;
        if (!NT_SUCCESS(st)) return st;
        if (val == expected) return STATUS_SUCCESS;
        const ULONGLONG now = KeQueryInterruptTime();
        if (now >= deadline) {
            DbgPrint("dada_isp: BU24619 poll reg=0x%04x expected=0x%02x got=0x%02x timeout\n",
                     reg_addr, expected, val);
            return STATUS_IO_TIMEOUT;
        }
        if (now < fast_until) {
            KeStallExecutionProcessor(200u);
        } else {
            SleepUs(1000u);
        }
    }
}

static NTSTATUS Bu24619PollDspReady(PUCHAR cci, UCHAR slave7, ULONG timeout_us,
                                    ULONG *out_irq, UCHAR *out_last) {
    const ULONGLONG start = KeQueryInterruptTime();
    const ULONGLONG fast_until = start + 50000ULL;
    const ULONGLONG deadline = start + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        UCHAR val = 0u;
        NTSTATUS st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_STATUS, 2u, &val, 1u, out_irq);
        if (out_last) *out_last = val;
        if (!NT_SUCCESS(st)) return st;
        /* BU24619 0x6024: bit 0 = DSP ready, bit 7 = bootrom mode (0x81). Hardware may report
         * status/mode bits [3:2] alongside bit 0 (e.g. 0x0d) once DSP starts running. */
        if ((val & 0x81u) == 0x01u) return STATUS_SUCCESS;
        const ULONGLONG now = KeQueryInterruptTime();
        if (now >= deadline) {
            DbgPrint("dada_isp: BU24619 poll DSP ready got=0x%02x timeout\n", val);
            return STATUS_IO_TIMEOUT;
        }
        if (now < fast_until) {
            KeStallExecutionProcessor(200u);
        } else {
            SleepUs(1000u);
        }
    }
}

static NTSTATUS Bu24619PollBootStatus(PUCHAR cci, UCHAR slave7, ULONG timeout_us,
                                      ULONG *out_irq, UCHAR *out_last) {
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        UCHAR val = 0u;
        NTSTATUS st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_STATUS, 2u, &val, 1u, out_irq);
        if (out_last) *out_last = val;
        if (!NT_SUCCESS(st)) return st;
        if (val == 0x81u || val == 0x01u) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) return STATUS_SUCCESS; /* ACKed on bus; proceed to pre-FW init */
        SleepUs(200u);
    }
}

static NTSTATUS Bu24619PollChecksum(PUCHAR cci, UCHAR slave7, ULONG expected_sum,
                                    ULONG timeout_us, ULONG *out_irq, ULONG *out_observed) {
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        UCHAR buf[4] = { 0 };
        NTSTATUS st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_FW_CHECKSUM, 2u, buf, 4u, out_irq);
        if (!NT_SUCCESS(st)) return st;
        const ULONG be32 = ((ULONG)buf[0] << 24) | ((ULONG)buf[1] << 16) | ((ULONG)buf[2] << 8) | (ULONG)buf[3];
        const ULONG le32 = ((ULONG)buf[3] << 24) | ((ULONG)buf[2] << 16) | ((ULONG)buf[1] << 8) | (ULONG)buf[0];
        if (out_observed) *out_observed = be32;
        if (be32 == expected_sum || le32 == expected_sum) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) {
            DbgPrint("dada_isp: BU24619 checksum mismatch expected=0x%08x be32=0x%08x le32=0x%08x\n",
                     expected_sum, be32, le32);
            return STATUS_DATA_ERROR;
        }
        SleepUs(200u);
    }
}

static ULONG Bu24619SumBytes(const UCHAR *buf, ULONG len) {
    ULONG sum = 0u;
    for (ULONG i = 0u; i < len; i++) {
        sum += (ULONG)buf[i];
    }
    return sum;
}

static NTSTATUS Bu24619StreamBlob(PUCHAR cci, UCHAR slave7, USHORT base_addr,
                                  const UCHAR *blob, ULONG bytes, ULONG *out_irq) {
    if ((ULONG)base_addr + bytes > 0x10000u) {
        return STATUS_INVALID_PARAMETER;
    }
    for (ULONG off = 0u; off < bytes; off += 8u) {
        const ULONG chunk = (bytes - off > 8u) ? 8u : (bytes - off);
        const USHORT reg_addr = (USHORT)(base_addr + off);
        NTSTATUS st = CciWriteReg(cci, CCI_MASTER_0, slave7,
                                  reg_addr, 2u, blob + off, chunk, out_irq);
        if (!NT_SUCCESS(st)) return st;
    }
    return STATUS_SUCCESS;
}

static VOID PopulateWideSscOisStatus(DADA_OIS_STATUS *s) {
    /*
     * SPEC.md Section 3 Hardware Contract:
     * Wide OIS (AK7323) is SSC/ADSP-owned APOIS on SSC I2C bus_instance=1.
     * NEVER touch QUPv3_1 (0xA8C000, wcd939x audio codec @ 0x0E) or SSC I2C!
     */
    RtlZeroMemory(s, sizeof(*s));
    s->LensId = DADA_LENS_WIDE;
    s->Model = DADA_OIS_AK7323_SSC;
    s->Supported = 1u;
    s->AppsDirect = 0u;
    s->SscApoisManaged = 1u;
    s->Mode = DADA_OIS_MODE_SSC_MANAGED;
    s->NtStatus = STATUS_SUCCESS;
}

static NTSTATUS ReadFirstAvailableBlob(const WCHAR *const *paths, ULONG path_count,
                                         PUCHAR *out_buf, ULONG *out_size, ULONG max_bytes) {
    NTSTATUS last = STATUS_OBJECT_NAME_NOT_FOUND;
    for (ULONG i = 0; i < path_count; i++) {
        last = ReadOptionalBlob(paths[i], out_buf, out_size, max_bytes);
        if (NT_SUCCESS(last)) return STATUS_SUCCESS;
    }
    return last;
}

static VOID Bu24619ReadFwBlobs(PUCHAR *out_prog, ULONG *out_prog_sz,
                                 PUCHAR *out_coeff, ULONG *out_coeff_sz,
                                 PUCHAR *out_mem, ULONG *out_mem_sz,
                                 ULONG *out_found_mask) {
    static const WCHAR *const kProgPaths[] = {
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\ois\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\bu24619.prog",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\bu24619.prog",
    };
    static const WCHAR *const kCoeffPaths[] = {
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\ois\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\bu24619.coeff",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\bu24619.coeff",
    };
    static const WCHAR *const kMemPaths[] = {
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\ois\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\bu24619.mem",
        L"\\??\\C:\\ProgramData\\Dada\\Isp\\firmware\\bu24619.mem",
    };

    *out_prog = NULL;  *out_prog_sz = 0u;
    *out_coeff = NULL; *out_coeff_sz = 0u;
    *out_mem = NULL;   *out_mem_sz = 0u;
    *out_found_mask = 0u;

    /* Prefer external extracted OIS blobs (C:\ProgramData\Dada\Isp\), then DadaFirmware (%13%\isp\), then own %13%. */
    WCHAR pkg_buf[3][DADA_PKG_DIR_MAX_CHARS];
    const WCHAR *pkg_list[3];
    ULONG pkg_n = 0u;
    (VOID)ReadFirstAvailableBlob(kProgPaths, RTL_NUMBER_OF(kProgPaths), out_prog, out_prog_sz, BU24619_MAX_BLOB_BYTES);
    if (!*out_prog) {
        if (DadaFwDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog", pkg_buf[0], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[0];
        if (DadaPkgDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog", pkg_buf[1], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[1];
        if (DadaPkgDirBuildPath(L"firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.prog", pkg_buf[2], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[2];
        if (pkg_n) (VOID)ReadFirstAvailableBlob(pkg_list, pkg_n, out_prog, out_prog_sz, BU24619_MAX_BLOB_BYTES);
    }
    if (*out_prog) *out_found_mask |= DADA_OIS_FW_BIT_PROG;

    pkg_n = 0u;
    (VOID)ReadFirstAvailableBlob(kCoeffPaths, RTL_NUMBER_OF(kCoeffPaths), out_coeff, out_coeff_sz, BU24619_MAX_BLOB_BYTES);
    if (!*out_coeff) {
        if (DadaFwDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff", pkg_buf[0], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[0];
        if (DadaPkgDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff", pkg_buf[1], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[1];
        if (DadaPkgDirBuildPath(L"firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.coeff", pkg_buf[2], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[2];
        if (pkg_n) (VOID)ReadFirstAvailableBlob(pkg_list, pkg_n, out_coeff, out_coeff_sz, BU24619_MAX_BLOB_BYTES);
    }
    if (*out_coeff) *out_found_mask |= DADA_OIS_FW_BIT_COEFF;

    pkg_n = 0u;
    (VOID)ReadFirstAvailableBlob(kMemPaths, RTL_NUMBER_OF(kMemPaths), out_mem, out_mem_sz, BU24619_MAX_BLOB_BYTES);
    if (!*out_mem) {
        if (DadaFwDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem", pkg_buf[0], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[0];
        if (DadaPkgDirBuildPath(L"isp\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem", pkg_buf[1], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[1];
        if (DadaPkgDirBuildPath(L"firmware\\dada_sunny_s5kjn5_bu24619_tele3x_i_ois_lsm6dsv.mem", pkg_buf[2], DADA_PKG_DIR_MAX_CHARS)) pkg_list[pkg_n++] = pkg_buf[2];
        if (pkg_n) (VOID)ReadFirstAvailableBlob(pkg_list, pkg_n, out_mem, out_mem_sz, BU24619_MAX_BLOB_BYTES);
    }
    if (*out_mem) *out_found_mask |= DADA_OIS_FW_BIT_MEM;
}

static NTSTATUS Bu24619BootAndInit(PUCHAR cci, UCHAR slave7,
                                   const UCHAR *prog, ULONG prog_sz,
                                   const UCHAR *coeff, ULONG coeff_sz,
                                   const UCHAR *mem, ULONG mem_sz,
                                   ULONG *out_irq, UCHAR *out_fail_step,
                                   UCHAR *out_last_u8, ULONG *out_obs_sum) {
    UCHAR fail_step = 0u;
    UCHAR last_reg_u8 = 0u;
    ULONG obs_sum = 0u;

    /* Stock OISDriver pre-FW init (+0x8c): wait 0x6024==0x81/0x01, write 0x6017..0x6019, 0xF010=0x00 */
    fail_step = 1u;
    NTSTATUS st = Bu24619PollBootStatus(cci, slave7, 200000u, out_irq, &last_reg_u8);
    if (NT_SUCCESS(st)) { fail_step = 2u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_BOOT_CFG0, 0x04u, out_irq); SleepUs(100u); }
    if (NT_SUCCESS(st)) { fail_step = 3u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_BOOT_CFG1, 0xAAu, out_irq); SleepUs(100u); }
    if (NT_SUCCESS(st)) { fail_step = 4u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_BOOT_CFG2, 0x2Au, out_irq); SleepUs(100u); }
    if (NT_SUCCESS(st)) { fail_step = 5u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_FW_DL_CTL, 0x00u, out_irq); SleepUs(200u); }

    /* Stream .prog -> 0x0000+, .coeff -> 0x1880+, .mem -> 0x4000+ and verify byte-sum in 0xF008 */
    if (NT_SUCCESS(st)) { fail_step = 6u; st = Bu24619StreamBlob(cci, slave7, BU24619_FW_PROG_BASE_ADDR, prog, prog_sz, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 7u; st = Bu24619StreamBlob(cci, slave7, BU24619_FW_COEFF_BASE_ADDR, coeff, coeff_sz, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 8u; st = Bu24619StreamBlob(cci, slave7, BU24619_FW_MEM_BASE_ADDR, mem, mem_sz, out_irq); }
    if (NT_SUCCESS(st)) {
        fail_step = 9u;
        const ULONG expected_sum = Bu24619SumBytes(prog, prog_sz) +
                                   Bu24619SumBytes(coeff, coeff_sz) +
                                   Bu24619SumBytes(mem, mem_sz);
        st = Bu24619PollChecksum(cci, slave7, expected_sum, 50000u, out_irq, &obs_sum);
    }

    /* Stock OISDriver post-FW DSP boot & init (+0xb4) */
    if (NT_SUCCESS(st)) { fail_step = 10u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_FW_DSP_START, 0x00u, out_irq); SleepUs(2000u); }
    if (NT_SUCCESS(st)) { fail_step = 11u; st = Bu24619PollDspReady(cci, slave7, 500000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) {
        fail_step = 12u;
        UCHAR fw_ver[4] = { 0 };
        st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_FW_VERSION, 2u, fw_ver, 4u, out_irq);
    }
    /* Note: Do NOT enable SERVO_CTRL (0x6020=0x01) before OIS mode/gyro init (steps 15..37);
     * steps 38..39 cleanly assert 0x6020=0x01 and poll 0x6024 after gyro setup completes. */
    if (NT_SUCCESS(st)) { fail_step = 15u; st = Bu24619WriteU8(cci, slave7, 0x6176u, 0x01u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 16u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 17u; st = Bu24619WriteU16Be(cci, slave7, 0x6170u, 0x07FFu, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 18u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 19u; st = Bu24619WriteU8(cci, slave7, 0x617Du, 0x00u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 20u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 21u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_MODE, 0xEBu, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 22u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 23u; st = Bu24619WriteU8(cci, slave7, 0x616Eu, 0x55u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 24u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 25u; st = Bu24619WriteU8(cci, slave7, 0x61F6u, 0x6Fu, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 26u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 27u; st = Bu24619WriteU8(cci, slave7, 0x6121u, 0x00u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 28u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 29u; st = Bu24619WriteU8(cci, slave7, 0x60AAu, 0x0Fu, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 30u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }

    /* Stock OISDriver lsm6dsv gyro interface setup (+0xac) */
    if (NT_SUCCESS(st)) { fail_step = 31u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_CTRL, 0x02u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 32u; st = Bu24619PollDspReady(cci, slave7, 500000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 33u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_ADDR, 0x70u, out_irq); }
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_VAL,  0x07u, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_ADDR, 0x71u, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_VAL,  0x09u, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_ADDR, 0x72u, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_VAL,  0x18u, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_ADDR, 0x6Fu, out_irq);
    if (NT_SUCCESS(st)) st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_REG_VAL,  0x00u, out_irq);
    if (NT_SUCCESS(st)) { fail_step = 34u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_GYRO_CTRL, 0x00u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 35u; st = Bu24619PollDspReady(cci, slave7, 500000u, out_irq, &last_reg_u8); }

    /* Default to STILL mode (0x6060 = 0x02) and ensure servo ON after gyro & mode setup */
    if (NT_SUCCESS(st)) { fail_step = 36u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_SCENE_MODE, 0x02u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 37u; st = Bu24619PollDspReady(cci, slave7, 500000u, out_irq, &last_reg_u8); }
    if (NT_SUCCESS(st)) { fail_step = 38u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_SERVO_CTRL, 0x01u, out_irq); }
    if (NT_SUCCESS(st)) { fail_step = 39u; st = Bu24619PollDspReady(cci, slave7, 300000u, out_irq, &last_reg_u8); }

    if (out_fail_step) *out_fail_step = fail_step;
    if (out_last_u8)   *out_last_u8   = last_reg_u8;
    if (out_obs_sum)   *out_obs_sum   = obs_sum;
    return st;
}

NTSTATUS DadaOisInit(_In_ ULONG lens_id, _In_ BOOLEAN load_fw, _Out_opt_ DADA_OIS_STATUS *out_status) {
    if (lens_id >= DADA_LENS_COUNT) {
        if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
        return STATUS_INVALID_PARAMETER;
    }

    if (lens_id == DADA_LENS_WIDE) {
        NTSTATUS lock_st = AcquireBusLock(0u);
        if (!NT_SUCCESS(lock_st)) {
            if (out_status) {
                RtlZeroMemory(out_status, sizeof(*out_status));
                out_status->LensId = lens_id;
                out_status->NtStatus = lock_st;
            }
            return lock_st;
        }
        PopulateWideSscOisStatus(&gOisStatus[lens_id]);
        if (out_status) *out_status = gOisStatus[lens_id];
        ReleaseBusLock(0u);
        return STATUS_SUCCESS;
    }

    if (lens_id != DADA_LENS_TELE3X) {
        if (out_status) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            out_status->LensId = lens_id;
            out_status->Model = DADA_OIS_NONE;
            out_status->Supported = 0u;
            out_status->NtStatus = STATUS_NOT_SUPPORTED;
        }
        return STATUS_NOT_SUPPORTED;
    }

    /* Tele 3x: BU24619 on CCI1 M0 (Apps-direct) */
    PUCHAR prog = NULL, coeff = NULL, mem = NULL;
    ULONG prog_sz = 0u, coeff_sz = 0u, mem_sz = 0u;
    ULONG found_mask = 0u;

    if (load_fw) {
        Bu24619ReadFwBlobs(&prog, &prog_sz, &coeff, &coeff_sz, &mem, &mem_sz, &found_mask);
    }

    NTSTATUS lock_st = AcquireBusLock(1u);
    if (!NT_SUCCESS(lock_st)) {
        if (prog) ExFreePoolWithTag(prog, 'fIsD');
        if (coeff) ExFreePoolWithTag(coeff, 'fIsD');
        if (mem) ExFreePoolWithTag(mem, 'fIsD');
        return lock_st;
    }
    OisSyncPowerCycleFlagLocked();

    DADA_OIS_STATUS *s = &gOisStatus[lens_id];
    RtlZeroMemory(s, sizeof(*s));
    s->LensId = lens_id;
    s->Model = DADA_OIS_BU24619;
    s->Supported = 1u;
    s->AppsDirect = 1u;
    s->SscApoisManaged = 0u;
    s->SlaveAddress7Bit = BU24619_SLAVE7_ADDR;
    s->FwFoundMask = found_mask;
    s->ProgBytes = prog_sz;
    s->CoeffBytes = coeff_sz;
    s->MemBytes = mem_sz;

    /* Graceful non-fatal fallback if optional .prog/.coeff/.mem blobs are absent */
    if (!load_fw || found_mask != DADA_OIS_FW_ALL_MASK) {
        s->FwLoaded = 0u;
        s->FallbackActive = 1u;
        s->Mode = DADA_OIS_MODE_FALLBACK_BYPASS;
        s->NtStatus = STATUS_SUCCESS;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        if (prog) ExFreePoolWithTag(prog, 'fIsD');
        if (coeff) ExFreePoolWithTag(coeff, 'fIsD');
        if (mem) ExFreePoolWithTag(mem, 'fIsD');
        return STATUS_SUCCESS;
    }

    VCM_STANDALONE_POWER pwr;
    NTSTATUS pwr_st = VcmEnsureCciReady(DADA_LENS_TELE3X, 1u, &pwr);
    if (!NT_SUCCESS(pwr_st)) {
        s->FallbackActive = 1u;
        s->Mode = DADA_OIS_MODE_FALLBACK_BYPASS;
        s->NtStatus = pwr_st;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        ExFreePoolWithTag(prog, 'fIsD');
        ExFreePoolWithTag(coeff, 'fIsD');
        ExFreePoolWithTag(mem, 'fIsD');
        return s->NtStatus;
    }

    OisEnsureTelePowerAndClocks();

    PUCHAR cci = MapMmio(DADA_CCI1_PHYS, DADA_CCI1_SIZE, FALSE);
    if (!cci) {
        VcmReleaseCciPower(&pwr);
        OisReleaseStandaloneTelePowerLocked();
        s->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        ExFreePoolWithTag(prog, 'fIsD');
        ExFreePoolWithTag(coeff, 'fIsD');
        ExFreePoolWithTag(mem, 'fIsD');
        return s->NtStatus;
    }

    static const UCHAR kBu24619Candidates[] = {
        BU24619_SLAVE7_ADDR, 0x3Eu, 0x1Fu, 0x0Eu, 0x38u, 0x39u, 0x24u, 0x25u
    };
    UCHAR slave7 = BU24619_SLAVE7_ADDR;
    NTSTATUS st = CciEnsureMasterReady(cci, CCI_MASTER_0, &s->CciVersion);
    if (NT_SUCCESS(st)) {
        NTSTATUS primary_st = STATUS_NO_SUCH_DEVICE;
        ULONG primary_irq = 0u;
        BOOLEAN acked = FALSE;
        for (ULONG ci = 0u; ci < (ULONG)(sizeof(kBu24619Candidates) / sizeof(kBu24619Candidates[0])); ci++) {
            UCHAR cand = kBu24619Candidates[ci];
            UCHAR ic_status = 0u;
            ULONG irq = 0u;
            NTSTATUS pst = CciReadReg(cci, CCI_MASTER_0, cand, BU24619_REG_STATUS, 2u, &ic_status, 1u, &irq);
            if (ci == 0u) {
                primary_st = pst;
                primary_irq = irq;
            }
            if (NT_SUCCESS(pst)) {
                slave7 = cand;
                s->SlaveAddress7Bit = cand;
                s->CciIrq = irq;
                st = pst;
                acked = TRUE;
                break;
            }
            if (pst != STATUS_NO_SUCH_DEVICE) {
                st = pst;
                s->CciIrq = irq;
                break;
            }
        }
        if (!acked && NT_SUCCESS(st)) {
            st = primary_st;
            s->CciIrq = primary_irq;
        }
    }
    UCHAR fail_step = 0u;
    UCHAR last_reg_u8 = 0u;
    ULONG obs_sum = 0u;

    if (NT_SUCCESS(st)) {
        st = Bu24619BootAndInit(cci, slave7, prog, prog_sz, coeff, coeff_sz, mem, mem_sz,
                                &s->CciIrq, &fail_step, &last_reg_u8, &obs_sum);
    }

    if (NT_SUCCESS(st)) {
        s->FwLoaded = 1u;
        s->FallbackActive = 0u;
        s->Mode = DADA_OIS_MODE_STILL;
        s->Reserved[0] = 0u;
        s->Reserved[1] = 0u;
        s->Reserved[2] = 0u;
    } else {
        s->FwLoaded = 0u;
        s->FallbackActive = 1u;
        s->Mode = DADA_OIS_MODE_FALLBACK_BYPASS;
        s->Reserved[0] = fail_step;
        s->Reserved[1] = last_reg_u8;
        s->Reserved[2] = (UCHAR)(obs_sum & 0xFFu);
        DbgPrint("dada_isp: BU24619 init failed step=%u st=0x%08x last_u8=0x%02x obs_sum=0x%08x\n",
                 fail_step, (ULONG)st, last_reg_u8, obs_sum);
    }
    s->NtStatus = st;

    MmUnmapIoSpace(cci, DADA_CCI1_SIZE);
    VcmReleaseCciPower(&pwr);
    if (!NT_SUCCESS(st)) {
        OisReleaseStandaloneTelePowerLocked();
    }
    if (out_status) *out_status = *s;
    ReleaseBusLock(1u);
    ExFreePoolWithTag(prog, 'fIsD');
    ExFreePoolWithTag(coeff, 'fIsD');
    ExFreePoolWithTag(mem, 'fIsD');
    return st;
}

NTSTATUS DadaOisSetMode(_In_ ULONG lens_id, _In_ ULONG mode, _Out_opt_ DADA_OIS_STATUS *out_status) {
    if (lens_id >= DADA_LENS_COUNT) return STATUS_INVALID_PARAMETER;

    if (lens_id == DADA_LENS_WIDE) {
        NTSTATUS lock_st = AcquireBusLock(0u);
        if (!NT_SUCCESS(lock_st)) {
            if (out_status) {
                RtlZeroMemory(out_status, sizeof(*out_status));
                out_status->LensId = lens_id;
                out_status->NtStatus = lock_st;
            }
            return lock_st;
        }
        PopulateWideSscOisStatus(&gOisStatus[lens_id]);
        /* Permit status query for SSC_MANAGED; reject Apps-direct register override cleanly */
        NTSTATUS st = (mode == DADA_OIS_MODE_SSC_MANAGED || mode == DADA_OIS_MODE_OFF)
                          ? STATUS_SUCCESS
                          : STATUS_NOT_SUPPORTED;
        gOisStatus[lens_id].NtStatus = st;
        if (out_status) *out_status = gOisStatus[lens_id];
        ReleaseBusLock(0u);
        return st;
    }

    if (lens_id != DADA_LENS_TELE3X) {
        if (out_status) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            out_status->LensId = lens_id;
            out_status->NtStatus = STATUS_NOT_SUPPORTED;
        }
        return STATUS_NOT_SUPPORTED;
    }

    NTSTATUS lock_st = AcquireBusLock(1u);
    if (!NT_SUCCESS(lock_st)) return lock_st;
    OisSyncPowerCycleFlagLocked();

    DADA_OIS_STATUS *s = &gOisStatus[lens_id];
    s->LensId = lens_id;
    s->Model = DADA_OIS_BU24619;
    s->Supported = 1u;
    s->AppsDirect = 1u;
    UCHAR slave7 = (s->SlaveAddress7Bit != 0u) ? (UCHAR)s->SlaveAddress7Bit : BU24619_SLAVE7_ADDR;
    s->SlaveAddress7Bit = slave7;

    if (!s->FwLoaded) {
        s->FallbackActive = 1u;
        s->Mode = (mode == DADA_OIS_MODE_OFF) ? DADA_OIS_MODE_OFF : DADA_OIS_MODE_FALLBACK_BYPASS;
        s->NtStatus = STATUS_SUCCESS;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        return STATUS_SUCCESS;
    }

    if (mode != DADA_OIS_MODE_OFF &&
        mode != DADA_OIS_MODE_CENTERING &&
        mode != DADA_OIS_MODE_STILL &&
        mode != DADA_OIS_MODE_MOVIE) {
        s->NtStatus = STATUS_INVALID_PARAMETER;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        return STATUS_INVALID_PARAMETER;
    }

    if (mode == DADA_OIS_MODE_OFF &&
        (!s->FwLoaded || s->Mode == DADA_OIS_MODE_OFF || s->Mode == DADA_OIS_MODE_FALLBACK_BYPASS || !IsCciClockReady(1u))) {
        s->Mode = DADA_OIS_MODE_OFF;
        s->NtStatus = STATUS_SUCCESS;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        return STATUS_SUCCESS;
    }

    VCM_STANDALONE_POWER pwr;
    NTSTATUS pwr_st = VcmEnsureCciReady(DADA_LENS_TELE3X, 1u, &pwr);
    if (!NT_SUCCESS(pwr_st)) {
        s->NtStatus = pwr_st;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        return s->NtStatus;
    }
    OisEnsureTelePowerAndClocks();

    PUCHAR cci = MapMmio(DADA_CCI1_PHYS, DADA_CCI1_SIZE, FALSE);
    if (!cci) {
        VcmReleaseCciPower(&pwr);
        s->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = *s;
        ReleaseBusLock(1u);
        return s->NtStatus;
    }

    NTSTATUS st = CciEnsureMasterReady(cci, CCI_MASTER_0, &s->CciVersion);
    if (NT_SUCCESS(st)) {
        UCHAR fail_step = 0u;
        UCHAR last_u8 = 0u;
        UCHAR ic_status = 0u;
        st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_STATUS, 2u, &ic_status, 1u, &s->CciIrq);
        if (NT_SUCCESS(st)) {
            last_u8 = ic_status;
            if ((ic_status & 0x81u) != 0x01u && ic_status != 0x81u) {
                /* Transient busy state: allow active DSP op to complete */
                (VOID)Bu24619PollDspReady(cci, slave7, 50000u, &s->CciIrq, &ic_status);
                last_u8 = ic_status;
            }
            if (ic_status == 0x81u && mode != DADA_OIS_MODE_OFF) {
                /* Standalone TopPower cycles can reset BU24619 back to BootROM (0x6024=0x81): reload FW cleanly */
                PUCHAR prog = NULL, coeff = NULL, mem = NULL;
                ULONG prog_sz = 0u, coeff_sz = 0u, mem_sz = 0u, found_mask = 0u;
                UCHAR boot_step = 0u, boot_u8 = 0u;
                ULONG obs_sum = 0u;
                Bu24619ReadFwBlobs(&prog, &prog_sz, &coeff, &coeff_sz, &mem, &mem_sz, &found_mask);
                if (found_mask == DADA_OIS_FW_ALL_MASK) {
                    st = Bu24619BootAndInit(cci, slave7, prog, prog_sz, coeff, coeff_sz, mem, mem_sz,
                                            &s->CciIrq, &boot_step, &boot_u8, &obs_sum);
                    fail_step = (UCHAR)(0x80u | boot_step);
                    last_u8 = boot_u8;
                } else {
                    st = STATUS_DEVICE_NOT_READY;
                    fail_step = 0xFEu;
                }
                if (prog)  ExFreePoolWithTag(prog, 'fIsD');
                if (coeff) ExFreePoolWithTag(coeff, 'fIsD');
                if (mem)   ExFreePoolWithTag(mem, 'fIsD');
            }
        }

        if (NT_SUCCESS(st)) {
            if (mode == DADA_OIS_MODE_OFF) {
                if (ic_status != 0x81u) {
                    fail_step = 1u;
                    st = Bu24619WriteU8(cci, slave7, BU24619_REG_SERVO_CTRL, 0x00u, &s->CciIrq);
                    if (NT_SUCCESS(st)) { fail_step = 2u; st = Bu24619PollDspReady(cci, slave7, 300000u, &s->CciIrq, &last_u8); }
                }
            } else if (mode == DADA_OIS_MODE_CENTERING) {
                /* Stock OISDriver +0x1e8 centering sequence: 0x6020=0x00 (disable gyro servo -> center), poll 0x6024 bit0=1 */
                fail_step = 3u;
                st = Bu24619WriteU8(cci, slave7, BU24619_REG_SERVO_CTRL, 0x00u, &s->CciIrq);
                if (NT_SUCCESS(st)) { fail_step = 4u; st = Bu24619PollDspReady(cci, slave7, 300000u, &s->CciIrq, &last_u8); }
            } else {
                /* Stock OISDriver +0x0e8/+0x148/+0x190/+0x198: ensure 0x6020==0x01 & 0x617D==0x00, then 0x6060=2/3 */
                const UCHAR scene = (mode == DADA_OIS_MODE_MOVIE) ? 0x03u : 0x02u;
                UCHAR cur20 = 0u;
                fail_step = 5u;
                st = CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_SERVO_CTRL, 2u, &cur20, 1u, &s->CciIrq);
                if (NT_SUCCESS(st) && cur20 != 0x01u) {
                    fail_step = 6u;
                    st = Bu24619WriteU8(cci, slave7, BU24619_REG_SERVO_CTRL, 0x01u, &s->CciIrq);
                    if (NT_SUCCESS(st)) { fail_step = 7u; st = Bu24619PollU8(cci, slave7, BU24619_REG_SERVO_CTRL, 0x01u, 300000u, &s->CciIrq, &last_u8); }
                    if (NT_SUCCESS(st)) { fail_step = 8u; st = Bu24619WriteU8(cci, slave7, 0x617Du, 0x00u, &s->CciIrq); }
                    if (NT_SUCCESS(st)) { fail_step = 9u; st = Bu24619PollDspReady(cci, slave7, 300000u, &s->CciIrq, &last_u8); }
                }
                if (NT_SUCCESS(st)) { fail_step = 10u; st = Bu24619WriteU8(cci, slave7, BU24619_REG_SCENE_MODE, scene, &s->CciIrq); }
                if (NT_SUCCESS(st)) { fail_step = 11u; st = Bu24619PollDspReady(cci, slave7, 300000u, &s->CciIrq, &last_u8); }
            }
        }
        if (NT_SUCCESS(st)) {
            s->Mode = mode;
            s->Reserved[0] = 0u;
            s->Reserved[1] = 0u;
            s->Reserved[2] = 0u;
        } else {
            UCHAR r20 = 0xFFu, r24 = 0xFFu, r60 = 0xFFu;
            ULONG diag_irq = s->CciIrq;
            (VOID)CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_SERVO_CTRL, 2u, &r20, 1u, &diag_irq);
            (VOID)CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_STATUS, 2u, &r24, 1u, &diag_irq);
            (VOID)CciReadReg(cci, CCI_MASTER_0, slave7, BU24619_REG_SCENE_MODE, 2u, &r60, 1u, &diag_irq);
            s->Reserved[0] = fail_step;
            s->Reserved[1] = last_u8;
            s->Reserved[2] = (UCHAR)(mode & 0xFFu);
            DbgPrint("dada_isp: BU24619 set_mode=%u failed step=%u st=0x%08x last_u8=0x%02x r20=0x%02x r24=0x%02x r60=0x%02x\n",
                     mode, fail_step, (ULONG)st, last_u8, r20, r24, r60);
        }
    }

    s->NtStatus = st;
    MmUnmapIoSpace(cci, DADA_CCI1_SIZE);
    VcmReleaseCciPower(&pwr);
    if (out_status) *out_status = *s;
    ReleaseBusLock(1u);
    return st;
}

NTSTATUS DadaOisShutdown(_In_ ULONG lens_id) {
    if (lens_id == DADA_LENS_WIDE) {
        NTSTATUS lock_st = AcquireBusLock(0u);
        if (!NT_SUCCESS(lock_st)) return lock_st;
        PopulateWideSscOisStatus(&gOisStatus[lens_id]);
        ReleaseBusLock(0u);
        return STATUS_SUCCESS;
    }
    if (lens_id != DADA_LENS_TELE3X) {
        return STATUS_NOT_SUPPORTED;
    }
    {
        NTSTATUS lock_st = AcquireBusLock(1u);
        if (!NT_SUCCESS(lock_st)) return lock_st;
        OisSyncPowerCycleFlagLocked();
        DADA_OIS_STATUS *s = &gOisStatus[lens_id];
        if (!s->FwLoaded || s->Mode == DADA_OIS_MODE_OFF || s->Mode == DADA_OIS_MODE_FALLBACK_BYPASS) {
            s->Mode = DADA_OIS_MODE_OFF;
            s->NtStatus = STATUS_SUCCESS;
            OisReleaseStandaloneTelePowerLocked();
            ReleaseBusLock(1u);
            return STATUS_SUCCESS;
        }
        ReleaseBusLock(1u);
    }
    NTSTATUS off_st = DadaOisSetMode(lens_id, DADA_OIS_MODE_OFF, NULL);
    if (NT_SUCCESS(AcquireBusLock(1u))) {
        OisReleaseStandaloneTelePowerLocked();
        ReleaseBusLock(1u);
    }
    return off_st;
}

VOID DadaOisGetStatus(_In_ ULONG lens_id, _Out_ DADA_OIS_STATUS *out_status) {
    if (!out_status) return;
    RtlZeroMemory(out_status, sizeof(*out_status));
    if (lens_id >= DADA_LENS_COUNT) {
        out_status->NtStatus = STATUS_INVALID_PARAMETER;
        return;
    }
    if (lens_id != DADA_LENS_WIDE && lens_id != DADA_LENS_TELE3X) {
        out_status->LensId = lens_id;
        out_status->Model = DADA_OIS_NONE;
        out_status->Supported = 0u;
        out_status->NtStatus = STATUS_NOT_SUPPORTED;
        return;
    }
    const ULONG bus_idx = (lens_id == DADA_LENS_WIDE) ? 0u : 1u;
    NTSTATUS lock_st = AcquireBusLock(bus_idx);
    if (!NT_SUCCESS(lock_st)) {
        out_status->LensId = lens_id;
        out_status->NtStatus = lock_st;
        return;
    }
    if (lens_id == DADA_LENS_WIDE && gOisStatus[lens_id].Model == DADA_OIS_NONE) {
        PopulateWideSscOisStatus(&gOisStatus[lens_id]);
    } else if (lens_id == DADA_LENS_TELE3X && gOisStatus[lens_id].Model == DADA_OIS_NONE) {
        gOisStatus[lens_id].LensId = lens_id;
        gOisStatus[lens_id].Model = DADA_OIS_BU24619;
        gOisStatus[lens_id].Supported = 1u;
        gOisStatus[lens_id].AppsDirect = 1u;
        gOisStatus[lens_id].SlaveAddress7Bit = BU24619_SLAVE7_ADDR;
    }
    *out_status = gOisStatus[lens_id];
    ReleaseBusLock(bus_idx);
}

/* ---- PM8550 SPMI Flash Implementation (0x1EE, SID 1, 0xEE00) ---- */
static NTSTATUS SpmiXfer(PUCHAR base, UCHAR reg, UCHAR *val, BOOLEAN write) {
    if (!base) return STATUS_DEVICE_NOT_READY;
    NTSTATUS last_err = STATUS_IO_TIMEOUT;
    for (ULONG attempt = 0u; attempt < 3u; attempt++) {
        if (attempt > 0u) KeStallExecutionProcessor(30u);
        if (write) {
            Wr32(base, 0x10u, *val);
        }
        Wr32(base, 0x00u, (write ? 0u : 0x08000000u) | ((ULONG)reg << 4));
        BOOLEAN timed_out = TRUE;
        for (ULONG i = 0u; i < 1000u; i++) {
            ULONG status = Rd32(base, 0x08u);
            if (status & 1u) {
                timed_out = FALSE;
                if (status & 0x0Eu) {
                    last_err = STATUS_IO_DEVICE_ERROR;
                    break;
                }
                if (!write) *val = (UCHAR)Rd32(base, 0x18u);
                return STATUS_SUCCESS;
            }
            KeStallExecutionProcessor(1u);
        }
        if (timed_out) last_err = STATUS_IO_TIMEOUT;
    }
    return last_err;
}

static NTSTATUS FlashReadReg(UCHAR reg, UCHAR *val) {
    if (!gFlash.Initialized || !gFlash.OwnershipOk || !gFlash.Observer) return STATUS_DEVICE_NOT_READY;
    return SpmiXfer(gFlash.Observer, reg, val, FALSE);
}

static NTSTATUS FlashWriteReg(UCHAR reg, UCHAR val) {
    if (!gFlash.Initialized || !gFlash.OwnershipOk || !gFlash.Channel) return STATUS_DEVICE_NOT_READY;
    return SpmiXfer(gFlash.Channel, reg, &val, TRUE);
}

static VOID FlashRefreshDiagRegsLocked(VOID) {
    if (!gFlash.Initialized || !gFlash.OwnershipOk || !gFlash.Observer) return;
    (VOID)FlashReadReg(FLASH_STATUS1_REG, &gFlash.Status.Status1);
    (VOID)FlashReadReg(FLASH_STATUS2_REG, &gFlash.Status.Status2);
    (VOID)FlashReadReg(FLASH_STATUS3_REG, &gFlash.Status.Status3);
}

static NTSTATUS FlashForceOffLocked(VOID) {
    if (!gFlash.Initialized || !gFlash.OwnershipOk || !gFlash.Channel) {
        gFlash.Status.ActiveMask = 0u;
        gFlash.Status.SafetyClamped = 0u;
        gFlash.Status.Mode = DADA_FLASH_MODE_OFF;
        return STATUS_SUCCESS;
    }

    NTSTATUS overall = STATUS_SUCCESS;
    NTSTATUS st = FlashWriteReg(FLASH_4CH_CHAN_EN_REG, 0x00u);
    if (!NT_SUCCESS(st)) overall = st;

    for (ULONG ch = 0u; ch < DADA_FLASH_MAX_CHANNELS; ch++) {
        st = FlashWriteReg((UCHAR)(FLASH_4CH_STROBE_BASE + ch), 0x00u);
        if (!NT_SUCCESS(st) && NT_SUCCESS(overall)) overall = st;
    }

    st = FlashWriteReg(FLASH_4CH_MODULE_EN_REG, 0x00u);
    if (!NT_SUCCESS(st) && NT_SUCCESS(overall)) overall = st;

    for (ULONG ch = 0u; ch < DADA_FLASH_MAX_CHANNELS; ch++) {
        (VOID)FlashWriteReg((UCHAR)(FLASH_4CH_ITARGET_BASE + ch), 0x00u);
        (VOID)FlashWriteReg((UCHAR)(FLASH_4CH_TIMER_BASE + ch), 0x00u);
        gFlash.Status.AppliedCurrentMa[ch] = 0u;
        gFlash.Status.AppliedDurationMs[ch] = 0u;
    }

    /* Clear latched fault/ramp interrupts and refresh status readback */
    (VOID)FlashWriteReg(FLASH_INT_LATCHED_CLR_REG, 0xFFu);
    FlashRefreshDiagRegsLocked();

    gFlash.Status.ActiveMask = 0u;
    gFlash.Status.SafetyClamped = 0u;
    gFlash.Status.Mode = DADA_FLASH_MODE_OFF;
    gFlash.Status.NtStatus = overall;
    return overall;
}

static VOID FlashUnmapLocked(VOID) {
    if (gFlash.Channel) {
        MmUnmapIoSpace(gFlash.Channel, 0x1000u);
        gFlash.Channel = NULL;
    }
    if (gFlash.Observer) {
        MmUnmapIoSpace(gFlash.Observer, 0x20u);
        gFlash.Observer = NULL;
    }
    gFlash.Initialized = FALSE;
    gFlash.OwnershipOk = FALSE;
}

NTSTATUS DadaFlashInit(_Out_opt_ DADA_FLASH_STATUS *out_status) {
    NTSTATUS lock_st = AcquireFlashLock();
    if (!NT_SUCCESS(lock_st)) {
        if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
        return lock_st;
    }

    if (gFlash.Initialized && gFlash.OwnershipOk) {
        FlashRefreshDiagRegsLocked();
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_SUCCESS;
    }

    FlashUnmapLocked();
    RtlZeroMemory(&gFlash, sizeof(gFlash));
    gFlash.Apid = MAXULONG;

    PUCHAR core = MapMmio(DADA_SPMI_CORE_PHYS, DADA_SPMI_CORE_SIZE, TRUE);
    PUCHAR cnfg = MapMmio(DADA_SPMI_CNFG_PHYS, DADA_SPMI_CNFG_SIZE, TRUE);
    if (!core || !cnfg) {
        if (cnfg) MmUnmapIoSpace(cnfg, DADA_SPMI_CNFG_SIZE);
        if (core) MmUnmapIoSpace(core, DADA_SPMI_CORE_SIZE);
        gFlash.Status.NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    const ULONG version = Rd32(core, 0u);
    const ULONG count = Rd32(core, 4u) & 0x7FFu;
    gFlash.SpmiVersion = version;
    gFlash.Status.SpmiVersion = version;
    gFlash.Status.Apid = MAXULONG;

    NTSTATUS st = STATUS_SUCCESS;
    if (version < 0x70000000u || version >= 0x80000000u || count == 0u || count > 1024u) {
        st = STATUS_NOT_SUPPORTED;
    }

    BOOLEAN found_ppid = FALSE;
    for (ULONG i = 0u; i < count && NT_SUCCESS(st); i++) {
        ULONG map = Rd32(core, 0x2000u + 4u * i);
        if (!map) continue;
        ULONG ppid = (map >> 8) & 0xFFFu;
        if (ppid != DADA_FLASH_PPID) continue;

        found_ppid = TRUE;
        ULONG owner = Rd32(cnfg, 4u * i) & 0x7u;
        gFlash.Apid = i;
        gFlash.SpmiOwner = owner;
        gFlash.Status.Apid = i;
        gFlash.Status.SpmiOwner = owner;
        if (owner == 0u) {
            gFlash.OwnershipOk = TRUE;
            gFlash.Status.OwnershipOk = 1u;
        }
        break;
    }

    MmUnmapIoSpace(cnfg, DADA_SPMI_CNFG_SIZE);
    MmUnmapIoSpace(core, DADA_SPMI_CORE_SIZE);

    if (!NT_SUCCESS(st)) {
        gFlash.Status.NtStatus = st;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return st;
    }
    if (!found_ppid || gFlash.Apid == MAXULONG) {
        gFlash.Status.NtStatus = STATUS_NOT_FOUND;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_NOT_FOUND;
    }
    if (!gFlash.OwnershipOk) {
        /* SPEC.md Section 3.4: fail cleanly if owned by another EE (owner != 0) */
        gFlash.Status.NtStatus = STATUS_ACCESS_DENIED;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_ACCESS_DENIED;
    }

    gFlash.Observer = MapMmio(DADA_SPMI_OBSRVR_PHYS + 0x20ULL * gFlash.Apid, 0x20u, FALSE);
    gFlash.Channel = MapMmio(DADA_SPMI_CHNLS_PHYS + 0x1000ULL * gFlash.Apid, 0x1000u, FALSE);
    if (!gFlash.Observer || !gFlash.Channel) {
        FlashUnmapLocked();
        gFlash.Status.NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    gFlash.Initialized = TRUE;

    UCHAR ptype = 0u, psub = 0u;
    st = FlashReadReg(FLASH_TYPE_REG, &ptype);
    if (NT_SUCCESS(st)) st = FlashReadReg(FLASH_SUBTYPE_REG, &psub);
    gFlash.Status.PeriphType = ptype;
    gFlash.Status.PeriphSubtype = psub;

    if (!NT_SUCCESS(st) || ptype != FLASH_TYPE_EXPECTED || psub != FLASH_SUBTYPE_4CH) {
        st = NT_SUCCESS(st) ? STATUS_NOT_SUPPORTED : st;
        FlashUnmapLocked();
        gFlash.Status.NtStatus = st;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return st;
    }

    /* Mask peripheral IRQs from firing to Apps and clear stale latched fault/ramp flags */
    (VOID)FlashWriteReg(FLASH_INT_EN_CLR_REG, 0xFFu);

    /* Guarantee flash/torch outputs are off at init */
    st = FlashForceOffLocked();
    if (!NT_SUCCESS(st)) {
        FlashUnmapLocked();
        gFlash.Status.Initialized = 0u;
        gFlash.Status.OwnershipOk = 0u;
        gFlash.Status.NtStatus = st;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return st;
    }

    gFlash.Status.Initialized = 1u;
    gFlash.Status.NtStatus = STATUS_SUCCESS;
    if (out_status) *out_status = gFlash.Status;
    ReleaseFlashLock();
    return STATUS_SUCCESS;
}

NTSTATUS DadaFlashSet(_In_ const DADA_FLASH_REQ *req, _Out_opt_ DADA_FLASH_STATUS *out_status) {
    if (!req) {
        if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
        return STATUS_INVALID_PARAMETER;
    }

    const DADA_FLASH_REQ in_req = *req;
    if (in_req.Mode > DADA_FLASH_MODE_FLASH) {
        if (out_status) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            out_status->NtStatus = STATUS_INVALID_PARAMETER;
        }
        return STATUS_INVALID_PARAMETER;
    }

    NTSTATUS lock_st = AcquireFlashLock();
    if (!NT_SUCCESS(lock_st)) {
        if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
        return lock_st;
    }

    if (!gFlash.Initialized || !gFlash.OwnershipOk) {
        ReleaseFlashLock();
        NTSTATUS init_st = DadaFlashInit(out_status);
        if (!NT_SUCCESS(init_st)) return init_st;
        lock_st = AcquireFlashLock();
        if (!NT_SUCCESS(lock_st)) {
            if (out_status) RtlZeroMemory(out_status, sizeof(*out_status));
            return lock_st;
        }
        if (!gFlash.Initialized || !gFlash.OwnershipOk) {
            gFlash.Status.NtStatus = STATUS_DEVICE_NOT_READY;
            if (out_status) *out_status = gFlash.Status;
            ReleaseFlashLock();
            return STATUS_DEVICE_NOT_READY;
        }
    }

    if (in_req.Mode == DADA_FLASH_MODE_OFF) {
        NTSTATUS off_st = FlashForceOffLocked();
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return off_st;
    }

    if ((in_req.ChannelMask & ~0x0Fu) != 0u) {
        gFlash.Status.NtStatus = STATUS_INVALID_PARAMETER;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_INVALID_PARAMETER;
    }
    /* abi.h / actuator_ois_flash.h contract: ChannelMask == 0 selects default 0x03 (led_switch_2) */
    const ULONG ch_mask = (in_req.ChannelMask != 0u) ? (in_req.ChannelMask & 0x0Fu) : DADA_FLASH_DEFAULT_CH_MASK;

    /* Always turn off active outputs before reprogramming limits and timers */
    NTSTATUS st = FlashForceOffLocked();
    if (!NT_SUCCESS(st)) {
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return st;
    }

    UCHAR ires_reg = 0u;
    UCHAR clamped_flag = 0u;
    const BOOLEAN is_flash = (in_req.Mode == DADA_FLASH_MODE_FLASH);

    /*
     * Program hardware safety timer and current limits BEFORE enabling strobe/channels:
     *   - flash_0/1: <= 850 mA flash, <= 100 mA torch, <= 300 ms duration
     *   - flash_2/3: <= 1500 mA flash, <= 500 mA torch, <= 1280 ms duration
     */
    for (ULONG ch = 0u; ch < DADA_FLASH_MAX_CHANNELS; ch++) {
        if ((ch_mask & (1u << ch)) == 0u) continue;

        uint32_t eff_ma = 0u, eff_ms = 0u;
        if (DadaFlashClampParams(ch, in_req.Mode, in_req.CurrentMa, in_req.DurationMs,
                                 &eff_ma, &eff_ms) != 0) {
            st = STATUS_INVALID_PARAMETER;
            goto fail_safe_off;
        }

        const ULONG max_ma = (ch < 2u)
                                 ? (is_flash ? DADA_FLASH_CH01_MAX_FLASH_MA : DADA_FLASH_CH01_MAX_TORCH_MA)
                                 : (is_flash ? DADA_FLASH_CH23_MAX_FLASH_MA : DADA_FLASH_CH23_MAX_TORCH_MA);
        const ULONG max_ms = (ch < 2u) ? DADA_FLASH_CH01_MAX_MS : DADA_FLASH_CH23_MAX_MS;
        if (in_req.CurrentMa > max_ma ||
            ((is_flash || in_req.DurationMs > 0u) && in_req.DurationMs != 0u &&
             (in_req.DurationMs < DADA_FLASH_MIN_MS || in_req.DurationMs > max_ms))) {
            clamped_flag = 1u;
        }

        ULONG itarg_steps = (eff_ma * 10u) / 125u;
        if (itarg_steps == 0u) itarg_steps = 1u;
        if (itarg_steps > 0x7Fu) itarg_steps = 0x7Fu;

        UCHAR tmr_reg = 0x00u;
        if (eff_ms > 0u) {
            ULONG tmr_steps = eff_ms / FLASH_TIMER_STEP_MS;
            if (tmr_steps == 0u) tmr_steps = 1u;
            if (tmr_steps > 128u) tmr_steps = 128u;
            tmr_reg = (UCHAR)(FLASH_TIMER_EN_BIT | ((tmr_steps - 1u) & 0x7Fu));
        }

        st = FlashWriteReg((UCHAR)(FLASH_4CH_TIMER_BASE + ch), tmr_reg);
        if (!NT_SUCCESS(st)) goto fail_safe_off;

        st = FlashWriteReg((UCHAR)(FLASH_4CH_ITARGET_BASE + ch), (UCHAR)(itarg_steps & 0x7Fu));
        if (!NT_SUCCESS(st)) goto fail_safe_off;

        /* Select SW strobe (FLASH_STROBE_HW_SW_SEL_BIT = 0) */
        st = FlashWriteReg((UCHAR)(FLASH_4CH_STROBE_BASE + ch), 0x00u);
        if (!NT_SUCCESS(st)) goto fail_safe_off;

        gFlash.Status.AppliedCurrentMa[ch] = eff_ma;
        gFlash.Status.AppliedDurationMs[ch] = eff_ms;
    }

    /* 0 = 12.5 mA/step across all 4 channels (matches dada.dtb qcom,ires-ua = 12500) */
    st = FlashWriteReg(FLASH_4CH_IRESOLUTION_REG, ires_reg);
    if (!NT_SUCCESS(st)) goto fail_safe_off;

    /* Clear any stale latched interrupts before arming module/channels */
    (VOID)FlashWriteReg(FLASH_INT_LATCHED_CLR_REG, 0xFFu);

    /* Enable module and requested channels only AFTER timer and current limits are armed */
    st = FlashWriteReg(FLASH_4CH_MODULE_EN_REG, FLASH_MODULE_EN_BIT);
    if (!NT_SUCCESS(st)) goto fail_safe_off;

    st = FlashWriteReg(FLASH_4CH_CHAN_EN_REG, (UCHAR)ch_mask);
    if (!NT_SUCCESS(st)) goto fail_safe_off;

    gFlash.Status.ActiveMask = (UCHAR)ch_mask;
    gFlash.Status.SafetyClamped = clamped_flag;
    gFlash.Status.Mode = in_req.Mode;
    FlashRefreshDiagRegsLocked();

    UCHAR int_rt = 0u, int_lat = 0u;
    (VOID)FlashReadReg(FLASH_INT_RT_STS_REG, &int_rt);
    (VOID)FlashReadReg(FLASH_INT_LATCHED_STS_REG, &int_lat);
    if (((int_rt | int_lat) & FLASH_INT_LED_FAULT_BIT) != 0u) {
        /* Immediate hardware LED fault (short/open/thermal): force off safely and preserve Status1..3 */
        const UCHAR s1 = gFlash.Status.Status1;
        const UCHAR s2 = gFlash.Status.Status2;
        const UCHAR s3 = gFlash.Status.Status3;
        (VOID)FlashForceOffLocked();
        gFlash.Status.Status1 = s1;
        gFlash.Status.Status2 = s2;
        gFlash.Status.Status3 = s3;
        gFlash.Status.NtStatus = STATUS_DEVICE_HARDWARE_ERROR;
        if (out_status) *out_status = gFlash.Status;
        ReleaseFlashLock();
        return STATUS_DEVICE_HARDWARE_ERROR;
    }

    gFlash.Status.NtStatus = STATUS_SUCCESS;
    if (out_status) *out_status = gFlash.Status;
    ReleaseFlashLock();
    return STATUS_SUCCESS;

fail_safe_off:
    (VOID)FlashForceOffLocked();
    gFlash.Status.NtStatus = st;
    if (out_status) *out_status = gFlash.Status;
    ReleaseFlashLock();
    return st;
}

NTSTATUS DadaFlashForceOff(VOID) {
    NTSTATUS lock_st = AcquireFlashLock();
    if (!NT_SUCCESS(lock_st)) return lock_st;
    NTSTATUS st = FlashForceOffLocked();
    ReleaseFlashLock();
    return st;
}

NTSTATUS DadaFlashGetStatus(_Out_ DADA_FLASH_STATUS *out_status) {
    if (!out_status) return STATUS_INVALID_PARAMETER;
    NTSTATUS lock_st = AcquireFlashLock();
    if (!NT_SUCCESS(lock_st)) {
        RtlZeroMemory(out_status, sizeof(*out_status));
        return lock_st;
    }
    if (!gFlash.Initialized || !gFlash.OwnershipOk) {
        ReleaseFlashLock();
        NTSTATUS init_st = DadaFlashInit(out_status);
        if (!NT_SUCCESS(init_st)) return init_st;
        lock_st = AcquireFlashLock();
        if (!NT_SUCCESS(lock_st)) {
            RtlZeroMemory(out_status, sizeof(*out_status));
            return lock_st;
        }
    }
    const BOOLEAN init_ok = gFlash.Initialized && gFlash.OwnershipOk;
    if (init_ok) {
        FlashRefreshDiagRegsLocked();
    }
    *out_status = gFlash.Status;
    ReleaseFlashLock();
    return init_ok ? STATUS_SUCCESS : STATUS_DEVICE_NOT_READY;
}

/* ---- Module Lifecycle ---- */
NTSTATUS DadaHwDevicesInit(_In_opt_ WDFDEVICE device) {
    gHwDevice = device;

    NTSTATUS st = EnsureWaitLock(&gFlashLock);
    if (NT_SUCCESS(st)) st = EnsureWaitLock(&gBusLocks[0]);
    if (NT_SUCCESS(st)) st = EnsureWaitLock(&gBusLocks[1]);
    if (!NT_SUCCESS(st)) return st;

    if (NT_SUCCESS(AcquireBusLock(0u))) {
        RtlZeroMemory(&gVcmStatus[DADA_LENS_WIDE], sizeof(DADA_VCM_STATUS));
        PopulateWideSscOisStatus(&gOisStatus[DADA_LENS_WIDE]);
        ReleaseBusLock(0u);
    }
    if (NT_SUCCESS(AcquireBusLock(1u))) {
        gTeleOisStandaloneOwned = FALSE;
        InterlockedExchange(&gTeleOisPowerCycled, 0);
        RtlZeroMemory(&gVcmStatus[DADA_LENS_TELE3X], sizeof(DADA_VCM_STATUS));
        RtlZeroMemory(&gOisStatus[DADA_LENS_TELE3X], sizeof(DADA_OIS_STATUS));
        ReleaseBusLock(1u);
    }
    return STATUS_SUCCESS;
}

VOID DadaHwDevicesPowerDown(VOID) {
    (VOID)DadaFlashForceOff();
    (VOID)DadaVcmParkAndStandby(DADA_LENS_WIDE);
    (VOID)DadaVcmParkAndStandby(DADA_LENS_TELE3X);
    (VOID)DadaOisShutdown(DADA_LENS_TELE3X);
    (VOID)DadaOisShutdown(DADA_LENS_WIDE);
}

VOID DadaHwDevicesCleanup(VOID) {
    DadaHwDevicesPowerDown();
    if (gVcmHrTimer != NULL) {
        ExDeleteTimer(gVcmHrTimer, TRUE, TRUE, NULL);
        gVcmHrTimer = NULL;
    }
    if (NT_SUCCESS(AcquireFlashLock())) {
        FlashUnmapLocked();
        ReleaseFlashLock();
    }

    /*
     * Delete standalone wait locks only if they had no WDFDEVICE parent;
     * otherwise WDF deletes child wait locks when gHwDevice is destroyed.
     * Always clear the cached handles unconditionally so device restart/re-add
     * recreates valid wait locks instead of referencing stale WDF handles.
     */
    if (gFlashLock != NULL) {
        if (gHwDevice == NULL) {
            WdfObjectDelete(gFlashLock);
        }
        gFlashLock = NULL;
    }
    for (ULONG i = 0u; i < 2u; i++) {
        if (gBusLocks[i] != NULL) {
            if (gHwDevice == NULL) {
                WdfObjectDelete(gBusLocks[i]);
            }
            gBusLocks[i] = NULL;
        }
    }
    gHwDevice = NULL;
}

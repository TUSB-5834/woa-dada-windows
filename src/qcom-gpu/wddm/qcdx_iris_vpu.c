/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8750 Iris VPU35 (vpu35_4v.mbn / HFI Gen2) Stage 1 Hardware Ignition.
 *
 * Verified against mainline Linux SM8750 drivers/media/platform/qcom/iris/*
 * and drivers/clk/qcom/{videocc,gcc}-sm8750.c + Xiaomi 15 live.dts:
 *   - Iris VPU MMIO:      0x0AA00000 (0xF0000 bytes, V6 aperture)
 *   - video_cc MMIO:      0x0AAF0000 (0x10000 bytes, PLL0 Taycan Elu 720 MHz)
 *   - Firmware carveout:  0x9C300000 (0x800000 = 8 MiB, inside UEFI Dada_Reserved_5)
 *   - Apps SMMU SIDs:     0x1940 (non_secure_cb), 0x1947 (non_secure_pixel_cb)
 *   - TZ PAS ID:          9 (IRIS_PAS_ID) + QCOM_SCM_MP_VIDEO_VAR (0x42000C08)
 *   - HFI Gen2 queues:    1 MiB contiguous WC in [0x80000000, 0xDFFFFFFF]
 */
#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"
#include "../../dada-smmu/abi.h"
#include "../../platform/lock.h"

/* External SMC helper shared with gpu-pas.c (gpu-smc.S) */
extern VOID GpuSmc(ULONGLONG *registers);

/* SM8750 physical hardware constants */
#define IRIS_VPU_PHYS               0x0AA00000ULL
#define IRIS_VPU_SIZE               0x000F0000u
#define IRIS_VIDEOCC_PHYS           0x0AAF0000ULL
#define IRIS_VIDEOCC_SIZE           0x00010000u
#define IRIS_FW_CARVEOUT_PHYS       0x9C300000ULL
#define IRIS_FW_CARVEOUT_SIZE       0x00800000u

#define IRIS_SMMU_SID_NON_SECURE    0x1940u
#define IRIS_SMMU_SID_PIXEL         0x1947u

#define IRIS_PAS_ID                 9ULL
#define IRIS_SCM_PAS_INIT_IMAGE     0x42000201ULL
#define IRIS_SCM_PAS_MEM_SETUP      0x42000202ULL
#define IRIS_SCM_PAS_AUTH_AND_RESET 0x42000205ULL
#define IRIS_SCM_PAS_SHUTDOWN       0x42000206ULL
#define IRIS_SCM_MP_VIDEO_VAR       0x42000C08ULL
#define IRIS_SCM_WQ_ACK             0x42002401ULL
#define IRIS_SCM_WQ_RESUME          0x42002402ULL
#define IRIS_SCM_WQ_GET             0xC2002403ULL

/* TZ CP config for VPU3/VPU35 (iris_platform_vpu3x.c) */
#define IRIS_CP_START               0x00000000u
#define IRIS_CP_SIZE                0x25800000u
#define IRIS_CP_NONPIXEL_START      0x01000000u
#define IRIS_CP_NONPIXEL_SIZE       0x24800000u

/* GCC video clock registers (gcc-sm8750.c) */
#define GCC_VIDEO_AHB_CBCR          0x32004u
#define GCC_VIDEO_AXI0_CBCR         0x32018u
#define GCC_VIDEO_AXI1_CBCR         0x32028u
#define GCC_VIDEO_XO_CBCR           0x32038u

/* video_cc registers (videocc-sm8750.c) */
#define VCC_PLL0_MODE               0x0000u
#define VCC_PLL0_OPMODE             0x0004u
#define VCC_PLL0_L_VAL              0x0010u
#define VCC_PLL0_ALPHA_VAL          0x0014u
#define VCC_PLL0_USER_CTL           0x0018u
#define VCC_PLL0_USER_CTL_U         0x001Cu
#define VCC_PLL0_CONFIG_CTL         0x0020u
#define VCC_PLL0_CONFIG_CTL_U       0x0024u
#define VCC_PLL0_CONFIG_CTL_U1      0x0028u

#define VCC_MVS0_CMD_RCGR           0x8000u
#define VCC_AHB_CMD_RCGR            0x8018u
#define VCC_MVS0C_GDSCR             0x8034u
#define VCC_MVS0C_CFG_GDSCR         0x8038u
#define VCC_MVS0C_DLY_REG           0x8040u
#define VCC_MVS0C_CBCR              0x804Cu
#define VCC_MVS0C_FREERUN_CBCR      0x805Cu
#define VCC_MVS0_GDSCR              0x8068u
#define VCC_MVS0_CFG_GDSCR          0x806Cu
#define VCC_MVS0_DLY_REG            0x8074u
#define VCC_MVS0_CBCR               0x807Cu
#define VCC_MVS0_FREERUN_CBCR       0x808Cu
#define VCC_MVS0_FREERUN_MEM        0x8090u
#define VCC_AHB_CBCR                0x80A4u
#define VCC_XO_CMD_RCGR             0x80BCu
#define VCC_XO_CBCR                 0x80D4u
#define VCC_SLEEP_CBCR              0x80F8u
#define VCC_MISC_CFG_REG            0x9F24u

/* Iris VPU V6 register offsets (iris_vpu_register_defines.h + iris_vpu_common.c) */
#define IRIS_CPU_CS_A2HSOFTINTCLR   0x000A001Cu
#define IRIS_CTRL_INIT              0x000A0048u
#define IRIS_CTRL_STATUS            0x000A004Cu
#define IRIS_QTBL_INFO              0x000A0050u
#define IRIS_QTBL_ADDR              0x000A0054u
#define IRIS_CPU_CS_SCIACMDARG3     0x000A0058u
#define IRIS_SFR_ADDR               0x000A005Cu
#define IRIS_UC_REGION_ADDR         0x000A0064u
#define IRIS_UC_REGION_SIZE         0x000A0068u
#define IRIS_CPU_CS_H2XSOFTINTEN    0x000A0148u
#define IRIS_CPU_IC_SOFTINT         0x000A0150u
#define IRIS_CPU_CS_X2RPMH          0x000A0168u

#define IRIS_WRAPPER_INTR_STATUS    0x000B000Cu
#define IRIS_WRAPPER_INTR_MASK      0x000B0010u
#define IRIS_WRAPPER_SPARE_0        0x000B0078u
#define IRIS_WRAPPER_CORE_PWR_ST    0x000B0080u
#define IRIS_WRAPPER_CORE_CLK_CFG   0x000B0088u

/* HFI Gen2 protocol constants (iris_hfi_gen2_defines.h + iris_hfi_common.h) */
#define IRIS_HFI_VIDEO_ARCH_LX              0x00000001u
#define IRIS_HFI_CMD_INIT                   0x01000001u
#define IRIS_HFI_PROP_IMAGE_VERSION         0x03000001u
#define IRIS_HFI_PROP_UBWC_MAX_CHANNELS     0x03000003u
#define IRIS_HFI_PROP_UBWC_MAL_LENGTH       0x03000004u
#define IRIS_HFI_PROP_UBWC_HBB              0x03000005u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL1        0x03000006u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL2        0x03000007u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL3        0x03000008u
#define IRIS_HFI_PROP_UBWC_BANK_SPREAD      0x03000009u

#define IRIS_HFI_PORT_NONE                  0x00000000u
#define IRIS_HFI_PAYLOAD_NONE               0x00000000u
#define IRIS_HFI_PAYLOAD_U32                0x00000001u

#define IRIS_HFI_HOST_NONE                  0x00000000u
#define IRIS_HFI_HOST_INTR_REQUIRED         0x00000001u
#define IRIS_HFI_HOST_RESPONSE_REQUIRED     0x00000002u
#define IRIS_HFI_HOST_NON_DISCARDABLE       0x00000004u
#define IRIS_HFI_HOST_GET_PROPERTY          0x00000008u

#define IRIS_HFI_FW_SUCCESS                 0x00000001u
#define IRIS_HFI_FW_SYSTEM_ERROR            0x00000008u

/* Shared queue memory layout inside a single 1 MiB UC_REGION */
#define IRIS_UC_REGION_BYTES        0x00100000u /* 1 MiB */
#define IRIS_QUEUE_RING_BYTES       0x00010000u /* 64 KiB per queue (16384 DWORDs) */
#define IRIS_SFR_OFFSET             0x000F0000u
#define IRIS_SFR_BYTES              0x00001000u
#define IRIS_IFACEQ_NUMQ            3u
#define IRIS_IFACEQ_DFLT_QHDR       0x0101u

#define IRIS_ELF_PT_LOAD            1u
#define IRIS_ELF_EM_XTENSA          0x5Eu
#define IRIS_MDT_TYPE_MASK          (7u << 24)
#define IRIS_MDT_TYPE_HASH          (2u << 24)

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
} IRIS_ELF32_EHDR;

typedef struct {
    ULONG Type;
    ULONG Offset;
    ULONG VAddr;
    ULONG PAddr;
    ULONG FileSz;
    ULONG MemSz;
    ULONG Flags;
    ULONG Align;
} IRIS_ELF32_PHDR;
#pragma pack(pop)

typedef struct {
    ULONG Status;
    ULONG StartAddr;
    USHORT QueueType;
    USHORT HeaderType;
    ULONG QSize;
    ULONG PktSize;
    ULONG PktDropCnt;
    ULONG RxWm;
    ULONG TxWm;
    ULONG RxReq;
    ULONG TxReq;
    ULONG RxIrqStatus;
    ULONG TxIrqStatus;
    ULONG ReadIdx;
    ULONG WriteIdx;
} IRIS_HFI_QHDR;

typedef struct {
    ULONG Version;
    ULONG Size;
    ULONG Qhdr0Offset;
    ULONG QhdrSize;
    ULONG NumQ;
    ULONG NumActiveQ;
    PVOID DeviceAddr;
    CHAR  Name[256];
    IRIS_HFI_QHDR QHdr[IRIS_IFACEQ_NUMQ];
} IRIS_HFI_QTBL_HDR;

typedef struct {
    ULONG Size;
    ULONG SessionId;
    ULONG HeaderId;
    ULONG Reserved[4];
    ULONG NumPackets;
} IRIS_HFI_HEADER;

typedef struct {
    ULONG Size;
    ULONG Type;
    ULONG Flags;
    ULONG PayloadInfo;
    ULONG Port;
    ULONG PacketId;
    ULONG Reserved[2];
} IRIS_HFI_PACKET;

C_ASSERT(sizeof(IRIS_HFI_QHDR) == 56u);
C_ASSERT(FIELD_OFFSET(IRIS_HFI_QTBL_HDR, QHdr) == 288u);
C_ASSERT(sizeof(IRIS_HFI_QTBL_HDR) == 456u);
C_ASSERT(sizeof(IRIS_HFI_HEADER) == 32u);
C_ASSERT(sizeof(IRIS_HFI_PACKET) == 32u);

typedef struct QCDX_IRIS_STATE {
    KMUTEX    Lock;
    BOOLEAN   LockInit;
    ULONG     State;         /* 0=off, 1=booting, 2=hfi_ready, 3=error */
    ULONG     LastStep;
    NTSTATUS  InitStatus;
    LONG      ScmStatus;
    ULONGLONG ScmResult;
    PUCHAR    VpuRegs;
    PUCHAR    VideoCc;
    PUCHAR    QueueVa;
    ULONGLONG QueuePhys;
    BOOLEAN   PasBooted;
    BOOLEAN   SmmuMapped;
    ULONG     SmmuSlots[2];
    ULONG     SmmuReason;
    ULONG     FwBytes;
    ULONG     FwPhNum;
    ULONG     HeaderId;
    ULONG     PacketId;
    ULONG     HfiInitOk;
    ULONG     HfiMsgCount;
    ULONG     HfiDbgCount;
    ULONG     LastMsgType;
    ULONG     LastMsgFlags;
    CHAR      FwVersion[96];
    CHAR      SfrText[64];
} QCDX_IRIS_STATE;

static __inline ULONG IrisRd(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static __inline VOID IrisWr(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID IrisSleepMs(ULONG ms) {
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static NTSTATUS IrisPoll(PUCHAR base, ULONG off, ULONG mask, ULONG expect, ULONG timeoutUs) {
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutUs * 10ULL;
    for (;;) {
        ULONG v = IrisRd(base, off);
        if (v == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((v & mask) == expect) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }
}

static NTSTATUS IrisWaitBranch(PUCHAR base, ULONG off, ULONG timeoutUs) {
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutUs * 10ULL;
    for (;;) {
        ULONG v = IrisRd(base, off);
        if (v == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((v & 1u) && ((v & 2u) || !(v & 0x80000000u) || ((v >> 28) & 7u) == 2u)) {
            return STATUS_SUCCESS;
        }
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }
}

static NTSTATUS IrisSetRcg(PUCHAR cc, ULONG cmdOff, ULONG cfgVal) {
    IrisWr(cc, cmdOff + 4u, cfgVal);
    IrisWr(cc, cmdOff, IrisRd(cc, cmdOff) | 1u);
    return IrisPoll(cc, cmdOff, 1u, 0u, 10000u);
}

static USHORT IrisDbHalf(GPU *g, ULONG off) {
    return (USHORT)(GpuRead(g->Db, off & ~3u) >> ((off & 3u) * 8u));
}

static NTSTATUS IrisVoteRail(GPU *g, PCSTR name, ULONG minLevel) {
    if (!g || !g->Db || !g->Rsc) return STATUS_DEVICE_NOT_READY;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = GpuDb(g, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st) || !len || (len & 1u)) return st;
    ULONG idx = MAXULONG;
    for (ULONG i = 0; i < len / 2u; i++) {
        USHORT v = IrisDbHalf(g, aux + i * 2u);
        if (v >= minLevel) {
            idx = i;
            break;
        }
        if (v) idx = i;
    }
    if (idx == MAXULONG) return STATUS_NOT_SUPPORTED;
    return GpuRscWrite(g, addr, idx);
}

static NTSTATUS IrisVoteBcm(GPU *g, PCSTR name, ULONG khz) {
    if (!g || !g->Db || !g->Rsc) return STATUS_DEVICE_NOT_READY;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = GpuDb(g, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st) || len < 8u || (aux & 3u) || aux > 0x20000u - 8u) return st;
    ULONG unit = GpuRead(g->Db, aux);
    ULONG width = GpuRead(g->Db, aux + 4u) & 0xFFFFu;
    if (!unit || !width) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONGLONG scaled = ((ULONGLONG)khz * width / 4u) * 1000ULL;
    ULONGLONG vote = scaled / unit;
    if (scaled && !vote) vote = 1ULL;
    if (vote > 0x3FFFu) vote = 0x3FFFu;
    ULONG cmd = 0x60000000u | (ULONG)vote;
    return GpuRscWrite(g, addr, cmd);
}

static BOOLEAN IrisCarveoutReserved(ULONGLONG base, ULONGLONG len) {
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (!ranges) return FALSE;
    BOOLEAN reserved = TRUE;
    for (ULONG i = 0; ranges[i].NumberOfBytes.QuadPart; i++) {
        ULONGLONG rStart = (ULONGLONG)ranges[i].BaseAddress.QuadPart;
        ULONGLONG rEnd = rStart + (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        if (rStart < base + len && rEnd > base) {
            reserved = FALSE;
            break;
        }
    }
    ExFreePool(ranges);
    return reserved;
}

static NTSTATUS IrisSmcInvokeRaw(const ULONGLONG request[8], ULONGLONG reg[8], QCDX_IRIS_STATE *s) {
    ULONGLONG id = request[0];
    ULONGLONG cookie = 0;
    const ULONGLONG end = KeQueryInterruptTime() + 30000000ULL; /* 3s */
    ULONG loops = 0;
    for (;;) {
        RtlCopyMemory(reg, request, 8u * sizeof(ULONGLONG));
        reg[0] = id;
        reg[6] = cookie;
        KeMemoryBarrier();
        GpuSmc(reg);
        s->ScmStatus = (LONG)reg[0];
        s->ScmResult = reg[1];
        if ((LONG)reg[0] != 1) return STATUS_SUCCESS;
        loops++;
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        if ((loops & 31u) == 0u) IrisSleepMs(1);
        id = reg[0];
        cookie = reg[6];
    }
}

static NTSTATUS IrisSmcCall(ULONGLONG fn, ULONGLONG arginfo,
                            ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
                            QCDX_IRIS_STATE *s) {
    PLATFORM_LOCK_GUARD pilGuard = {0};
    NTSTATUS lockSt = PlatformPilLockAcquire(&pilGuard);
    if (!NT_SUCCESS(lockSt)) return lockSt;

    const ULONGLONG original[8] = { fn, arginfo, a0, a1, a2, a3, 0, 0 };
    ULONGLONG req[8], reg[8];
    NTSTATUS result = STATUS_DEVICE_BUSY;
    RtlCopyMemory(req, original, sizeof(req));

    for (ULONG step = 0; step < 32u; step++) {
        NTSTATUS st = IrisSmcInvokeRaw(req, reg, s);
        if (!NT_SUCCESS(st)) {
            result = st;
            goto out;
        }
        if ((LONG)reg[0] == -12 && req[0] == fn) {
            IrisSleepMs(30);
            continue;
        }
        if (reg[0] != 2ULL && reg[0] != 3ULL) {
            result = (reg[0] == 0ULL && reg[1] == 0ULL) ? STATUS_SUCCESS : STATUS_DEVICE_HARDWARE_ERROR;
            goto out;
        }
        const ULONGLONG queue = reg[1];
        const ULONGLONG ctx = reg[2];
        BOOLEAN wake = (reg[0] == 3ULL);
        if (!wake) {
            const ULONGLONG getReq[8] = { IRIS_SCM_WQ_GET, 0, 0, 0, 0, 0, 0, 0 };
            const ULONGLONG end = KeQueryInterruptTime() + 30000000ULL;
            BOOLEAN ready = FALSE;
            do {
                st = IrisSmcInvokeRaw(getReq, reg, s);
                if (!NT_SUCCESS(st)) break;
                if (reg[0] == 0ULL && reg[1] == queue && (reg[2] == 1ULL || reg[2] == 2ULL)) {
                    ready = TRUE;
                    break;
                }
                IrisSleepMs(1);
            } while (KeQueryInterruptTime() < end);
            if (!ready) {
                result = STATUS_IO_TIMEOUT;
                goto out;
            }
        }
        RtlZeroMemory(req, sizeof(req));
        req[0] = wake ? IRIS_SCM_WQ_ACK : IRIS_SCM_WQ_RESUME;
        req[1] = 1ULL;
        req[2] = ctx;
    }

out:
    PlatformLockRelease(&pilGuard);
    return result;
}

static NTSTATUS IrisMapSmmuStreams(QCDX_IRIS_STATE *s) {
    if (s->SmmuMapped) return STATUS_SUCCESS;

    DECLARE_CONST_UNICODE_STRING(devName, DADA_SMMU_DEVICE_NT_PATH);
    PFILE_OBJECT fileObj = NULL;
    PDEVICE_OBJECT devObj = NULL;
    NTSTATUS st = IoGetDeviceObjectPointer((PUNICODE_STRING)&devName,
                                           FILE_READ_DATA | FILE_WRITE_DATA,
                                           &fileObj, &devObj);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    DADA_SMMU_MAP_REQ req;
    DADA_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    req.size = sizeof(req);
    req.version = DADA_SMMU_BROKER_VERSION;
    req.client_tag = 0x33555056u; /* "VPU3" */
    req.count = 2u;
    req.ids[0] = IRIS_SMMU_SID_NON_SECURE;
    req.ids[1] = IRIS_SMMU_SID_PIXEL;
    req.masks[0] = 0u;
    req.masks[1] = 0u;

    KEVENT evt;
    IO_STATUS_BLOCK iosb;
    KeInitializeEvent(&evt, NotificationEvent, FALSE);
    RtlZeroMemory(&iosb, sizeof(iosb));

    PIRP irp = IoBuildDeviceIoControlRequest(DADA_SMMU_MAP_STREAMS_IOCTL,
                                             devObj,
                                             &req, sizeof(req),
                                             &rep, sizeof(rep),
                                             FALSE,
                                             &evt,
                                             &iosb);
    if (!irp) {
        ObDereferenceObject(fileObj);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    st = IoCallDriver(devObj, irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, NULL);
        st = iosb.Status;
    }
    ObDereferenceObject(fileObj);

    s->SmmuReason = rep.route_reason;
    s->SmmuSlots[0] = rep.slots[0];
    s->SmmuSlots[1] = rep.slots[1];
    if (NT_SUCCESS(st) && rep.route_reason == DSB_OK) {
        s->SmmuMapped = TRUE;
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(st) ? STATUS_DEVICE_CONFIGURATION_ERROR : st;
}

static NTSTATUS IrisReadFirmwareFile(const WCHAR *pathStr, PUCHAR *outBuf, ULONG *outBytes) {
    UNICODE_STRING path;
    RtlInitUnicodeString(&path, pathStr);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 ||
        fsi.EndOfFile.QuadPart > (LONGLONG)IRIS_FW_CARVEOUT_SIZE) {
        ZwClose(h);
        return NT_SUCCESS(st) ? STATUS_INVALID_IMAGE_FORMAT : st;
    }

    ULONG len = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR buf = ExAllocatePool2(POOL_FLAG_NON_PAGED, len, QCDX_TAG);
    if (!buf) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER off;
    off.QuadPart = 0;
    st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, len, &off, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st) || iosb.Information != len) {
        ExFreePoolWithTag(buf, QCDX_TAG);
        return NT_SUCCESS(st) ? STATUS_END_OF_FILE : st;
    }

    *outBuf = buf;
    *outBytes = len;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisLoadAndAuthFirmware(QCDX_IRIS_STATE *s) {
    if (s->PasBooted) return STATUS_SUCCESS;

    PUCHAR fw = NULL;
    ULONG fwLen = 0;
    NTSTATUS st = IrisReadFirmwareFile(L"\\??\\C:\\Dada\\M3\\firmware\\vpu35_4v.mbn", &fw, &fwLen);
    if (!NT_SUCCESS(st)) {
        st = IrisReadFirmwareFile(L"\\SystemRoot\\System32\\drivers\\vpu35_4v.mbn", &fw, &fwLen);
    }
    if (!NT_SUCCESS(st)) return st;

    s->FwBytes = fwLen;
    if (fwLen < sizeof(IRIS_ELF32_EHDR)) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    const IRIS_ELF32_EHDR *eh = (const IRIS_ELF32_EHDR *)fw;
    if (eh->Ident[0] != 0x7Fu || eh->Ident[1] != 'E' || eh->Ident[2] != 'L' || eh->Ident[3] != 'F' ||
        eh->Ident[4] != 1u || eh->Machine != IRIS_ELF_EM_XTENSA ||
        eh->PhEntSize != sizeof(IRIS_ELF32_PHDR) || !eh->PhNum || eh->PhNum > 64u ||
        (ULONGLONG)eh->PhOff + (ULONGLONG)eh->PhNum * sizeof(IRIS_ELF32_PHDR) > fwLen) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    s->FwPhNum = eh->PhNum;

    const IRIS_ELF32_PHDR *ph = (const IRIS_ELF32_PHDR *)(fw + eh->PhOff);
    ULONG hdrSize = ph[0].FileSz;
    ULONG hashOff = 0, hashSize = 0;
    ULONG minPAddr = MAXULONG;
    ULONG maxEnd = 0;
    BOOLEAN hasLoad = FALSE;

    for (ULONG i = 0; i < eh->PhNum; i++) {
        if ((ph[i].Flags & IRIS_MDT_TYPE_MASK) == IRIS_MDT_TYPE_HASH) {
            hashOff = ph[i].Offset;
            hashSize = ph[i].FileSz;
            continue;
        }
        if (ph[i].Type != IRIS_ELF_PT_LOAD || !ph[i].MemSz) continue;
        if (ph[i].FileSz > ph[i].MemSz ||
            (ULONGLONG)ph[i].Offset + ph[i].FileSz > fwLen) {
            ExFreePoolWithTag(fw, QCDX_TAG);
            return STATUS_INVALID_IMAGE_FORMAT;
        }
        if (ph[i].PAddr < minPAddr) minPAddr = ph[i].PAddr;
        if (ph[i].PAddr + ph[i].MemSz > maxEnd) maxEnd = ph[i].PAddr + ph[i].MemSz;
        hasLoad = TRUE;
    }

    if (!hasLoad || !hdrSize || !hashSize || hdrSize > fwLen ||
        (ULONGLONG)hashOff + hashSize > fwLen ||
        maxEnd <= minPAddr || (maxEnd - minPAddr) > IRIS_FW_CARVEOUT_SIZE) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    ULONG metaBytes = hdrSize + hashSize;
    ULONG metaAlloc = (metaBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    high.QuadPart = 0xFFFFFFFFLL;
    PUCHAR meta = MmAllocateContiguousMemorySpecifyCache(metaAlloc, low, high, bound, MmNonCached);
    if (!meta) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    RtlZeroMemory(meta, metaAlloc);
    RtlCopyMemory(meta, fw, hdrSize);
    RtlCopyMemory(meta + hdrSize, fw + hashOff, hashSize);
    KeMemoryBarrier();

    s->LastStep = 61u;
    ULONGLONG metaPhys = (ULONGLONG)MmGetPhysicalAddress(meta).QuadPart;
    st = IrisSmcCall(IRIS_SCM_PAS_INIT_IMAGE, 0x82ULL, IRIS_PAS_ID, metaPhys, 0ULL, 0ULL, s);
    if (!NT_SUCCESS(st)) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return st;
    }

    s->LastStep = 62u;
    st = IrisSmcCall(IRIS_SCM_PAS_MEM_SETUP, 0x3ULL, IRIS_PAS_ID,
                     IRIS_FW_CARVEOUT_PHYS, IRIS_FW_CARVEOUT_SIZE, 0ULL, s);
    if (!NT_SUCCESS(st)) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return st;
    }

    s->LastStep = 63u;
    PHYSICAL_ADDRESS carvePa;
    carvePa.QuadPart = (LONGLONG)IRIS_FW_CARVEOUT_PHYS;
    PUCHAR carveVa = MmMapIoSpaceEx(carvePa, IRIS_FW_CARVEOUT_SIZE,
                                    PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!carveVa) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    RtlZeroMemory(carveVa, IRIS_FW_CARVEOUT_SIZE);
    for (ULONG i = 0; i < eh->PhNum; i++) {
        if (ph[i].Type != IRIS_ELF_PT_LOAD || !ph[i].MemSz) continue;
        if ((ph[i].Flags & IRIS_MDT_TYPE_MASK) == IRIS_MDT_TYPE_HASH) continue;
        ULONG dstOff = ph[i].PAddr - minPAddr;
        if (ph[i].FileSz) {
            RtlCopyMemory(carveVa + dstOff, fw + ph[i].Offset, ph[i].FileSz);
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(carveVa, IRIS_FW_CARVEOUT_SIZE);
    ExFreePoolWithTag(fw, QCDX_TAG);
    fw = NULL;

    s->LastStep = 64u;
    st = IrisSmcCall(IRIS_SCM_PAS_AUTH_AND_RESET, 0x1ULL, IRIS_PAS_ID, 0ULL, 0ULL, 0ULL, s);
    MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
    if (!NT_SUCCESS(st)) return st;

    s->PasBooted = TRUE;

    s->LastStep = 65u;
    /* Configure TZ non-secure video address split [0..0x25800000) secure, [0x25800000..0xE0000000) non-secure. */
    st = IrisSmcCall(IRIS_SCM_MP_VIDEO_VAR, 0x4ULL,
                     IRIS_CP_START, IRIS_CP_SIZE,
                     IRIS_CP_NONPIXEL_START, IRIS_CP_NONPIXEL_SIZE, s);
    return st;
}

static NTSTATUS IrisPowerAndClocksOn(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (!a->Hardware.Gcc) return STATUS_DEVICE_NOT_READY;

    s->LastStep = 20u;
    /* Vote RPMh power rails & config NOC (best-effort if already voted by AOP/display). */
    (VOID)IrisVoteRail(&a->Hardware, "mxc.lvl", 256u);
    (VOID)IrisVoteRail(&a->Hardware, "mmcx.lvl", 256u);
    (VOID)IrisVoteBcm(&a->Hardware, "CN1", 57000u);

    s->LastStep = 30u;
    /* Enable GCC video interface/AXI clocks */
    PUCHAR gcc = a->Hardware.Gcc;
    IrisWr(gcc, GCC_VIDEO_AHB_CBCR, IrisRd(gcc, GCC_VIDEO_AHB_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_XO_CBCR, IrisRd(gcc, GCC_VIDEO_XO_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_AXI1_CBCR, IrisRd(gcc, GCC_VIDEO_AXI1_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_AXI0_CBCR, IrisRd(gcc, GCC_VIDEO_AXI0_CBCR) | 1u);
    KeStallExecutionProcessor(100);

    s->LastStep = 40u;
    if (!s->VideoCc) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_VIDEOCC_PHYS;
        s->VideoCc = MmMapIoSpaceEx(pa, IRIS_VIDEOCC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (!s->VideoCc) return STATUS_INSUFFICIENT_RESOURCES;
    }
    PUCHAR cc = s->VideoCc;

    /* clk_sm8750_regs_configure (videocc-sm8750.c:400) */
    IrisWr(cc, VCC_MVS0_DLY_REG, IrisRd(cc, VCC_MVS0_DLY_REG) | 0x03E00000u);
    IrisWr(cc, VCC_MVS0C_DLY_REG, IrisRd(cc, VCC_MVS0C_DLY_REG) | 0x03E00000u);
    IrisWr(cc, VCC_MISC_CFG_REG, IrisRd(cc, VCC_MISC_CFG_REG) | 1u);

    /* Enable critical video_cc CBCRs */
    IrisWr(cc, VCC_AHB_CBCR, IrisRd(cc, VCC_AHB_CBCR) | 1u);
    IrisWr(cc, VCC_SLEEP_CBCR, IrisRd(cc, VCC_SLEEP_CBCR) | 1u);
    IrisWr(cc, VCC_XO_CBCR, IrisRd(cc, VCC_XO_CBCR) | 1u);

    s->LastStep = 41u;
    /* Configure & lock video_cc_pll0 (Taycan Elu @ 720 MHz) */
    if (!(IrisRd(cc, VCC_PLL0_MODE) & 0x80000000u)) {
        IrisWr(cc, VCC_PLL0_L_VAL, 0x25u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x8000u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL, 0x19660387u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U, 0x098060A0u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U1, 0xB416CB20u);
        IrisWr(cc, VCC_PLL0_USER_CTL, 0x00000000u);
        IrisWr(cc, VCC_PLL0_USER_CTL_U, 0x00000002u);
        IrisWr(cc, VCC_PLL0_OPMODE, 0u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 4u);
        IrisWr(cc, VCC_PLL0_OPMODE, 1u);
        NTSTATUS pllSt = IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
        if (!NT_SUCCESS(pllSt)) return pllSt;
        IrisWr(cc, VCC_PLL0_USER_CTL, IrisRd(cc, VCC_PLL0_USER_CTL) | 1u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 1u);
    }

    s->LastStep = 42u;
    /* Program RCGs: AHB=19.2MHz, XO=19.2MHz, MVS0=PLL0/1 (720 MHz) */
    NTSTATUS st = IrisSetRcg(cc, VCC_AHB_CMD_RCGR, 0x000u);
    if (NT_SUCCESS(st)) st = IrisSetRcg(cc, VCC_XO_CMD_RCGR, 0x000u);
    if (NT_SUCCESS(st)) st = IrisSetRcg(cc, VCC_MVS0_CMD_RCGR, 0x101u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 43u;
    /* Power on video_cc_mvs0c_gdsc (controller domain) */
    ULONG g = IrisRd(cc, VCC_MVS0C_GDSCR);
    g = (g & ~0x00FFF001u) | (2u << 20) | (2u << 16) | (6u << 12) | (1u << 11);
    IrisWr(cc, VCC_MVS0C_GDSCR, g);
    st = IrisPoll(cc, VCC_MVS0C_CFG_GDSCR, (1u << 16), (1u << 16), 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 44u;
    /* Enable controller clocks */
    IrisWr(cc, VCC_MVS0C_FREERUN_CBCR, IrisRd(cc, VCC_MVS0C_FREERUN_CBCR) | 1u);
    IrisWr(cc, VCC_MVS0C_CBCR, IrisRd(cc, VCC_MVS0C_CBCR) | 1u);
    st = IrisWaitBranch(cc, VCC_MVS0C_FREERUN_CBCR, 10000u);
    if (NT_SUCCESS(st)) st = IrisWaitBranch(cc, VCC_MVS0C_CBCR, 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 45u;
    /* Power on video_cc_mvs0_gdsc (vcodec0 HW domain) */
    g = IrisRd(cc, VCC_MVS0_GDSCR);
    g = (g & ~0x00FFF001u) | (2u << 20) | (2u << 16) | (6u << 12) | (1u << 11);
    IrisWr(cc, VCC_MVS0_GDSCR, g);
    st = IrisPoll(cc, VCC_MVS0_CFG_GDSCR, (1u << 16), (1u << 16), 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 46u;
    /* Enable vcodec0 clocks (mvs0_freerun_clk has mem_enable_invert=true at +0x8090 BIT(3)) */
    IrisWr(cc, VCC_MVS0_FREERUN_MEM, IrisRd(cc, VCC_MVS0_FREERUN_MEM) & ~(1u << 3));
    IrisWr(cc, VCC_MVS0_FREERUN_CBCR, IrisRd(cc, VCC_MVS0_FREERUN_CBCR) | 1u);
    IrisWr(cc, VCC_MVS0_CBCR, IrisRd(cc, VCC_MVS0_CBCR) | 1u);
    st = IrisWaitBranch(cc, VCC_MVS0_FREERUN_CBCR, 10000u);
    if (NT_SUCCESS(st)) st = IrisWaitBranch(cc, VCC_MVS0_CBCR, 10000u);
    return st;
}

static NTSTATUS IrisInitQueues(QCDX_IRIS_STATE *s) {
    if (!s->QueueVa) {
        PHYSICAL_ADDRESS low, high, bound;
        low.QuadPart = 0x80000000LL;
        high.QuadPart = 0xDFFFFFFFLL;
        bound.QuadPart = 0LL;
        s->QueueVa = MmAllocateContiguousMemorySpecifyCache(
            IRIS_UC_REGION_BYTES, low, high, bound, MmWriteCombined);
        if (!s->QueueVa) return STATUS_INSUFFICIENT_RESOURCES;
        s->QueuePhys = (ULONGLONG)MmGetPhysicalAddress(s->QueueVa).QuadPart;
        if (s->QueuePhys < 0x25800000ULL || s->QueuePhys + IRIS_UC_REGION_BYTES > 0xE0000000ULL) {
            MmFreeContiguousMemorySpecifyCache(s->QueueVa, IRIS_UC_REGION_BYTES, MmWriteCombined);
            s->QueueVa = NULL;
            s->QueuePhys = 0ULL;
            return STATUS_INVALID_ADDRESS;
        }
    }

    RtlZeroMemory(s->QueueVa, IRIS_UC_REGION_BYTES);
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    tbl->Version = 0u;
    tbl->Size = sizeof(IRIS_HFI_QTBL_HDR);
    tbl->Qhdr0Offset = FIELD_OFFSET(IRIS_HFI_QTBL_HDR, QHdr);
    tbl->QhdrSize = sizeof(IRIS_HFI_QHDR);
    tbl->NumQ = IRIS_IFACEQ_NUMQ;
    tbl->NumActiveQ = IRIS_IFACEQ_NUMQ;
    tbl->DeviceAddr = (PVOID)s;
    RtlCopyMemory(tbl->Name, "iris-hfi-queues", 16u);

    for (ULONG q = 0; q < IRIS_IFACEQ_NUMQ; q++) {
        ULONG ringOff = (ULONG)sizeof(IRIS_HFI_QTBL_HDR) + q * IRIS_QUEUE_RING_BYTES;
        IRIS_HFI_QHDR *qh = &tbl->QHdr[q];
        qh->Status = 1u;
        qh->StartAddr = (ULONG)(s->QueuePhys + ringOff);
        qh->QueueType = (USHORT)q;
        qh->HeaderType = IRIS_IFACEQ_DFLT_QHDR;
        qh->QSize = IRIS_QUEUE_RING_BYTES / sizeof(ULONG);
        qh->PktSize = 0u;
        qh->RxWm = 1u;
        qh->TxWm = 1u;
        qh->RxReq = (q == 2u) ? 0u : 1u;
        qh->TxReq = 0u;
        qh->ReadIdx = 0u;
        qh->WriteIdx = 0u;
    }

    /* SFR header: first DWORD holds SFR size in bytes */
    *(volatile ULONG *)(s->QueueVa + IRIS_SFR_OFFSET) = IRIS_SFR_BYTES;
    KeMemoryBarrier();
    return STATUS_SUCCESS;
}

static NTSTATUS IrisQueueWrite(QCDX_IRIS_STATE *s, const VOID *pkt, ULONG pktSize) {
    if (!s->QueueVa || !pkt || !pktSize || (pktSize & 3u) || pktSize >= IRIS_QUEUE_RING_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    volatile IRIS_HFI_QHDR *qh = &tbl->QHdr[0];
    PUCHAR ring = s->QueueVa + sizeof(IRIS_HFI_QTBL_HDR);

    ULONG wBytes = qh->WriteIdx * 4u;
    ULONG rBytes = qh->ReadIdx * 4u;
    ULONG avail = (wBytes < rBytes) ? (rBytes - wBytes) : (IRIS_QUEUE_RING_BYTES - (wBytes - rBytes));
    if (avail <= pktSize) return STATUS_INSUFFICIENT_RESOURCES;

    qh->TxReq = 0u;
    ULONG nextW = wBytes + pktSize;
    if (nextW < IRIS_QUEUE_RING_BYTES) {
        RtlCopyMemory(ring + wBytes, pkt, pktSize);
    } else {
        ULONG tail = IRIS_QUEUE_RING_BYTES - wBytes;
        RtlCopyMemory(ring + wBytes, pkt, tail);
        if (pktSize > tail) {
            RtlCopyMemory(ring, (const UCHAR *)pkt + tail, pktSize - tail);
        }
        nextW = pktSize - tail;
    }
    KeMemoryBarrier();
    qh->WriteIdx = nextW / 4u;
    KeMemoryBarrier();
    IrisWr(s->VpuRegs, IRIS_CPU_IC_SOFTINT, 1u);
    return STATUS_SUCCESS;
}

static BOOLEAN IrisQueueRead(QCDX_IRIS_STATE *s, ULONG qIdx, VOID *outBuf, ULONG outCap, ULONG *outSize) {
    if (!s->QueueVa || qIdx >= IRIS_IFACEQ_NUMQ || !outBuf || outCap < 32u) return FALSE;
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    volatile IRIS_HFI_QHDR *qh = &tbl->QHdr[qIdx];
    PUCHAR ring = s->QueueVa + sizeof(IRIS_HFI_QTBL_HDR) + qIdx * IRIS_QUEUE_RING_BYTES;

    KeMemoryBarrier();
    ULONG wBytes = qh->WriteIdx * 4u;
    ULONG rBytes = qh->ReadIdx * 4u;
    if (rBytes == wBytes || rBytes >= IRIS_QUEUE_RING_BYTES || wBytes >= IRIS_QUEUE_RING_BYTES) {
        if (qIdx == 1u) qh->RxReq = 1u;
        KeMemoryBarrier();
        return FALSE;
    }

    ULONG pktSize = *(volatile ULONG *)(ring + rBytes);
    if (!pktSize || pktSize > IRIS_QUEUE_RING_BYTES || (pktSize & 3u)) {
        qh->ReadIdx = wBytes / 4u;
        KeMemoryBarrier();
        return FALSE;
    }

    ULONG copyBytes = (pktSize <= outCap) ? pktSize : outCap;
    ULONG nextR = rBytes + pktSize;
    if (rBytes + copyBytes <= IRIS_QUEUE_RING_BYTES) {
        RtlCopyMemory(outBuf, ring + rBytes, copyBytes);
    } else {
        ULONG tail = IRIS_QUEUE_RING_BYTES - rBytes;
        RtlCopyMemory(outBuf, ring + rBytes, tail);
        RtlCopyMemory((UCHAR *)outBuf + tail, ring, copyBytes - tail);
    }
    if (nextR >= IRIS_QUEUE_RING_BYTES) nextR -= IRIS_QUEUE_RING_BYTES;

    if (qIdx == 1u) qh->RxReq = 1u;
    qh->ReadIdx = nextR / 4u;
    KeMemoryBarrier();
    if (outSize) *outSize = pktSize;
    return TRUE;
}

static VOID IrisAppendPkt(IRIS_HFI_HEADER *hdr, ULONG type, ULONG flags,
                          ULONG payloadInfo, ULONG port, ULONG *pktId,
                          const VOID *payload, ULONG payloadBytes) {
    IRIS_HFI_PACKET *pkt = (IRIS_HFI_PACKET *)((UCHAR *)hdr + hdr->Size);
    ULONG total = (ULONG)sizeof(IRIS_HFI_PACKET) + payloadBytes;
    RtlZeroMemory(pkt, total);
    pkt->Size = total;
    pkt->Type = type;
    pkt->Flags = flags;
    pkt->PayloadInfo = payloadInfo;
    pkt->Port = port;
    pkt->PacketId = (*pktId)++;
    if (payload && payloadBytes) {
        RtlCopyMemory((UCHAR *)pkt + sizeof(IRIS_HFI_PACKET), payload, payloadBytes);
    }
    hdr->NumPackets++;
    hdr->Size += total;
}

static VOID IrisCaptureSfr(QCDX_IRIS_STATE *s) {
    if (!s->QueueVa) return;
    const CHAR *src = (const CHAR *)(s->QueueVa + IRIS_SFR_OFFSET + 4u);
    RtlZeroMemory(s->SfrText, sizeof(s->SfrText));
    for (ULONG i = 0; i < sizeof(s->SfrText) - 1u; i++) {
        CHAR c = src[i];
        if (!c) break;
        s->SfrText[i] = (c >= 0x20 && c < 0x7F) ? c : ' ';
    }
}

static NTSTATUS IrisDrainMessages(QCDX_IRIS_STATE *s, ULONG expectType, ULONG timeoutMs, BOOLEAN *gotOk) {
    UCHAR pktBuf[1024];
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutMs * 10000ULL;
    if (gotOk) *gotOk = FALSE;

    while (KeQueryInterruptTime() < end) {
        /* Clear any pending A2H soft interrupt */
        ULONG intr = IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_STATUS);
        if (intr & (0xCu | 0x40000000u)) {
            IrisWr(s->VpuRegs, IRIS_CPU_CS_A2HSOFTINTCLR, 1u);
        }

        ULONG dbgSize = 0;
        while (IrisQueueRead(s, 2u, pktBuf, sizeof(pktBuf), &dbgSize)) {
            s->HfiDbgCount++;
        }

        ULONG msgSize = 0;
        while (IrisQueueRead(s, 1u, pktBuf, sizeof(pktBuf), &msgSize)) {
            s->HfiMsgCount++;
            if (msgSize < sizeof(IRIS_HFI_HEADER)) continue;
            const IRIS_HFI_HEADER *hdr = (const IRIS_HFI_HEADER *)pktBuf;
            ULONG off = (ULONG)sizeof(IRIS_HFI_HEADER);
            ULONG lim = (msgSize < sizeof(pktBuf)) ? msgSize : (ULONG)sizeof(pktBuf);
            for (ULONG i = 0; i < hdr->NumPackets && off + sizeof(IRIS_HFI_PACKET) <= lim; i++) {
                const IRIS_HFI_PACKET *p = (const IRIS_HFI_PACKET *)(pktBuf + off);
                if (p->Size < sizeof(IRIS_HFI_PACKET) || off + p->Size > lim) break;
                s->LastMsgType = p->Type;
                s->LastMsgFlags = p->Flags;
                if (p->Flags & IRIS_HFI_FW_SYSTEM_ERROR) {
                    IrisCaptureSfr(s);
                    return STATUS_DEVICE_HARDWARE_ERROR;
                }
                if (p->Type == IRIS_HFI_PROP_IMAGE_VERSION && p->Size > sizeof(IRIS_HFI_PACKET)) {
                    const UCHAR *ver = (const UCHAR *)p + sizeof(IRIS_HFI_PACKET);
                    ULONG vlen = p->Size - (ULONG)sizeof(IRIS_HFI_PACKET);
                    if (vlen > sizeof(s->FwVersion) - 1u) vlen = sizeof(s->FwVersion) - 1u;
                    RtlZeroMemory(s->FwVersion, sizeof(s->FwVersion));
                    for (ULONG k = 0; k < vlen; k++) {
                        UCHAR ch = ver[k];
                        s->FwVersion[k] = (ch >= 0x20u && ch < 0x7Fu) ? (CHAR)ch : ' ';
                    }
                    while (vlen > 0u && s->FwVersion[vlen - 1u] == ' ') {
                        s->FwVersion[--vlen] = '\0';
                    }
                }
                if (p->Type == expectType) {
                    if (expectType == IRIS_HFI_CMD_INIT) {
                        if (p->Flags & IRIS_HFI_FW_SUCCESS) {
                            s->HfiInitOk = 1u;
                            if (gotOk) *gotOk = TRUE;
                            return STATUS_SUCCESS;
                        }
                        return STATUS_UNSUCCESSFUL;
                    }
                    if (gotOk) *gotOk = TRUE;
                    return STATUS_SUCCESS;
                }
                off += p->Size;
            }
        }
        IrisSleepMs(2);
    }
    IrisCaptureSfr(s);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS IrisBootLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (s->State == 2u) return STATUS_SUCCESS;
    s->State = 1u;
    s->LastStep = 10u;
    s->InitStatus = STATUS_PENDING;
    s->HfiInitOk = 0u;
    s->HfiMsgCount = 0u;
    s->HfiDbgCount = 0u;
    RtlZeroMemory(s->FwVersion, sizeof(s->FwVersion));
    RtlZeroMemory(s->SfrText, sizeof(s->SfrText));

    if (!IrisCarveoutReserved(IRIS_FW_CARVEOUT_PHYS, IRIS_FW_CARVEOUT_SIZE)) {
        s->InitStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        s->State = 3u;
        return s->InitStatus;
    }

    NTSTATUS st = IrisPowerAndClocksOn(a, s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 50u;
    st = IrisMapSmmuStreams(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 60u;
    st = IrisLoadAndAuthFirmware(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 70u;
    st = IrisInitQueues(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 80u;
    if (!s->VpuRegs) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_VPU_PHYS;
        s->VpuRegs = MmMapIoSpaceEx(pa, IRIS_VPU_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (!s->VpuRegs) {
            s->InitStatus = STATUS_INSUFFICIENT_RESOURCES;
            s->State = 3u;
            return s->InitStatus;
        }
    }

    /* Preset & unmask interrupts */
    IrisWr(s->VpuRegs, IRIS_WRAPPER_CORE_CLK_CFG, 0u);
    IrisWr(s->VpuRegs, IRIS_WRAPPER_INTR_MASK, IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_MASK) & ~0xCu);

    /* Setup UC_REGION, QTBL, SFR (+ VIDEO_ARCH_LX=1), VPU35 bootup register */
    IrisWr(s->VpuRegs, IRIS_UC_REGION_ADDR, (ULONG)s->QueuePhys);
    IrisWr(s->VpuRegs, IRIS_UC_REGION_SIZE, IRIS_UC_REGION_BYTES);
    IrisWr(s->VpuRegs, IRIS_QTBL_ADDR, (ULONG)s->QueuePhys);
    IrisWr(s->VpuRegs, IRIS_QTBL_INFO, 1u);
    IrisWr(s->VpuRegs, IRIS_SFR_ADDR, (ULONG)(s->QueuePhys + IRIS_SFR_OFFSET) + IRIS_HFI_VIDEO_ARCH_LX);
    IrisWr(s->VpuRegs, IRIS_WRAPPER_SPARE_0, 1u);

    /* Trigger firmware boot & poll CTRL_STATUS */
    s->LastStep = 81u;
    IrisWr(s->VpuRegs, IRIS_CTRL_INIT, 1u);
    IrisWr(s->VpuRegs, IRIS_CPU_CS_SCIACMDARG3, 1u);

    ULONG ctrlSt = 0u;
    for (ULONG tries = 0; tries < 2000u; tries++) {
        ctrlSt = IrisRd(s->VpuRegs, IRIS_CTRL_STATUS);
        if (ctrlSt != 0u) break;
        KeStallExecutionProcessor(100);
    }
    if (!ctrlSt || (ctrlSt & 0xFEu) != 0u) {
        IrisCaptureSfr(s);
        s->InitStatus = ctrlSt ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
        s->State = 3u;
        return s->InitStatus;
    }

    IrisWr(s->VpuRegs, IRIS_CPU_CS_H2XSOFTINTEN, 1u);
    IrisWr(s->VpuRegs, IRIS_CPU_CS_X2RPMH, 0u);

    /* Send HFI Gen2 HFI_CMD_INIT + SM8750 UBWC 5.0 HBB=16 parameters */
    s->LastStep = 90u;
    UCHAR cmdBuf[512];
    RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)cmdBuf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = 0u;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;

    ULONG vArch = IRIS_HFI_VIDEO_ARCH_LX;
    ULONG vMaxCh = 8u;   /* UBWC 5.0 macrotile 8-channel */
    ULONG vMal = 32u;    /* UBWC 5.0 min access length 32B */
    ULONG vHbb = 16u;    /* SM8750 highest_bank_bit = 16 */
    ULONG vSwzl1 = 0u;   /* UBWC 5.0 swizzle lvl1 = 0 */
    ULONG vSwzl2 = 1u;   /* UBWC 5.0 swizzle lvl2 = 1 */
    ULONG vSwzl3 = 1u;   /* UBWC 5.0 swizzle lvl3 = 1 */
    ULONG vSpread = 1u;  /* UBWC 5.0 bank spreading = 1 */

    IrisAppendPkt(hdr, IRIS_HFI_CMD_INIT,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED | IRIS_HFI_HOST_NON_DISCARDABLE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vArch, sizeof(vArch));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_MAX_CHANNELS, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vMaxCh, sizeof(vMaxCh));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_MAL_LENGTH, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vMal, sizeof(vMal));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_HBB, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vHbb, sizeof(vHbb));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL1, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl1, sizeof(vSwzl1));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL2, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl2, sizeof(vSwzl2));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL3, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl3, sizeof(vSwzl3));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_BANK_SPREAD, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSpread, sizeof(vSpread));

    st = IrisQueueWrite(s, hdr, hdr->Size);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 91u;
    BOOLEAN ok = FALSE;
    st = IrisDrainMessages(s, IRIS_HFI_CMD_INIT, 500u, &ok);
    if (!NT_SUCCESS(st) || !ok) {
        s->InitStatus = NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
        s->State = 3u;
        return s->InitStatus;
    }

    /* Query live firmware version string via HFI_PROP_IMAGE_VERSION */
    s->LastStep = 95u;
    RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = 0u;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;
    IrisAppendPkt(hdr, IRIS_HFI_PROP_IMAGE_VERSION,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED | IRIS_HFI_HOST_GET_PROPERTY,
                  IRIS_HFI_PAYLOAD_NONE, IRIS_HFI_PORT_NONE, &s->PacketId, NULL, 0u);
    if (NT_SUCCESS(IrisQueueWrite(s, hdr, hdr->Size))) {
        (VOID)IrisDrainMessages(s, IRIS_HFI_PROP_IMAGE_VERSION, 300u, &ok);
    }

    s->LastStep = 99u;
    s->InitStatus = STATUS_SUCCESS;
    s->State = 2u;
    return STATUS_SUCCESS;
}

static VOID IrisShutdownLocked(QCDX_IRIS_STATE *s) {
    if (s->PasBooted) {
        (VOID)IrisSmcCall(IRIS_SCM_PAS_SHUTDOWN, 0x1ULL, IRIS_PAS_ID, 0ULL, 0ULL, 0ULL, s);
        s->PasBooted = FALSE;
    }
    if (s->VpuRegs) {
        MmUnmapIoSpace(s->VpuRegs, IRIS_VPU_SIZE);
        s->VpuRegs = NULL;
    }
    if (s->VideoCc) {
        MmUnmapIoSpace(s->VideoCc, IRIS_VIDEOCC_SIZE);
        s->VideoCc = NULL;
    }
    if (s->QueueVa) {
        MmFreeContiguousMemorySpecifyCache(s->QueueVa, IRIS_UC_REGION_BYTES, MmWriteCombined);
        s->QueueVa = NULL;
        s->QueuePhys = 0ULL;
    }
    s->State = 0u;
    s->HfiInitOk = 0u;
}

static QCDX_IRIS_STATE *IrisEnsureState(QCDX_ADAPTER *a) {
    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    if (s) return s;
    s = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*s), QCDX_TAG);
    if (!s) return NULL;
    KeInitializeMutex(&s->Lock, 0);
    s->LockInit = TRUE;
    s->InitStatus = STATUS_NOT_SUPPORTED;
    if (InterlockedCompareExchangePointer(&a->IrisVpu, s, NULL) != NULL) {
        ExFreePoolWithTag(s, QCDX_TAG);
        return (QCDX_IRIS_STATE *)a->IrisVpu;
    }
    return s;
}

NTSTATUS QcdxIrisHandleInfoEscape(QCDX_ADAPTER *a, qct_escape_dada_iris_info_t *info) {
    if (!a || !info) return STATUS_INVALID_PARAMETER;
    ULONG reqAction = info->action;
    RtlZeroMemory((UCHAR *)info + sizeof(qct_escape_header_t),
                  sizeof(*info) - sizeof(qct_escape_header_t));
    info->action = reqAction;
    info->enabled = a->EnableIrisVpu;

    if (!a->EnableIrisVpu) {
        info->initStatus = (int32_t)STATUS_NOT_SUPPORTED;
        return STATUS_SUCCESS;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        info->initStatus = (int32_t)STATUS_INVALID_DEVICE_STATE;
        return STATUS_SUCCESS;
    }

    QCDX_IRIS_STATE *s = IrisEnsureState(a);
    if (!s) {
        info->initStatus = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (reqAction == 1u) {
        (VOID)IrisBootLocked(a, s);
    } else if (reqAction == 2u) {
        IrisShutdownLocked(s);
        s->InitStatus = STATUS_SUCCESS;
    }

    info->state = s->State;
    info->lastStep = s->LastStep;
    info->initStatus = (int32_t)s->InitStatus;
    info->scmStatus = (int32_t)s->ScmStatus;
    info->scmResult = s->ScmResult;
    if (s->VpuRegs) {
        info->ctrlStatus = IrisRd(s->VpuRegs, IRIS_CTRL_STATUS);
        info->intrStatus = IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_STATUS);
        info->corePowerSt = IrisRd(s->VpuRegs, IRIS_WRAPPER_CORE_PWR_ST);
    }
    if (s->VideoCc) {
        info->pllMode = IrisRd(s->VideoCc, VCC_PLL0_MODE);
        info->mvs0cGdscr = IrisRd(s->VideoCc, VCC_MVS0C_GDSCR);
        info->mvs0Gdscr = IrisRd(s->VideoCc, VCC_MVS0_GDSCR);
    }
    info->smmuSlots[0] = s->SmmuSlots[0];
    info->smmuSlots[1] = s->SmmuSlots[1];
    info->smmuReason = s->SmmuReason;
    info->hfiInitOk = s->HfiInitOk;
    info->hfiMsgCount = s->HfiMsgCount;
    info->hfiDbgCount = s->HfiDbgCount;
    info->lastMsgType = s->LastMsgType;
    info->lastMsgFlags = s->LastMsgFlags;
    info->queuePhys = s->QueuePhys;
    info->fwBytes = s->FwBytes;
    info->fwPhNum = s->FwPhNum;
    RtlCopyMemory(info->fwVersion, s->FwVersion, sizeof(info->fwVersion));
    RtlCopyMemory(info->sfrText, s->SfrText, sizeof(info->sfrText));
    KeReleaseMutex(&s->Lock, FALSE);
    return STATUS_SUCCESS;
}

VOID QcdxIrisShutdown(QCDX_ADAPTER *a) {
    if (!a) return;
    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)InterlockedExchangePointer(&a->IrisVpu, NULL);
    if (!s) return;
    if (s->LockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
        IrisShutdownLocked(s);
        KeReleaseMutex(&s->Lock, FALSE);
    }
    ExFreePoolWithTag(s, QCDX_TAG);
}

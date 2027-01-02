/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * SM8750 IPA v5.5 + GSI v5.5 lazy-started kernel data plane for Xiaomi 15 (dada).
 *
 * Safety invariants:
 *  - Zero hardware touch / zero pool allocation / zero threads at OS boot (ModemD0Entry).
 *  - Activated strictly on explicit DADA_MODEM_IPA_START_IOCTL at PASSIVE_LEVEL.
 *  - Routes Apps SMMU SIDs {0x4A0, 0x4A2} via standalone \Device\DadaSmmu (never touches dada_touch).
 *  - Uses polled GSI event rings (zero UEFI/ACPI GIC IRQ modifications required).
 */
#include "modem.h"
#include "../dada-smmu/abi.h"

/* ---------------- IPA v5.5 register offsets (base 0x03F40000) ---------------- */
#define IPA_REG_FLAVOR_0                    0x00000000u
#define IPA_REG_COMP_CFG                    0x00000048u
#define IPA_REG_ROUTE                       0x00000054u
#define IPA_REG_SHARED_MEM_SIZE             0x0000005Cu
#define IPA_REG_QSB_MAX_WRITES              0x00000070u
#define IPA_REG_QSB_MAX_READS               0x00000074u
#define IPA_REG_FILT_ROUT_CACHE_FLUSH       0x00000404u
#define IPA_REG_LOCAL_PKT_PROC_CNTXT        0x00000478u
#define IPA_REG_IDLE_INDICATION_CFG         0x000004A8u
#define IPA_REG_QTIME_TIMESTAMP_CFG         0x000004ACu
#define IPA_REG_TIMERS_XO_CLK_DIV_CFG       0x000004B0u
#define IPA_REG_TIMERS_PULSE_GRAN_CFG       0x000004B4u
#define IPA_REG_SRC_RSRC_GRP_01(n)          (0x00000500u + (n) * 0x20u)
#define IPA_REG_SRC_RSRC_GRP_23(n)          (0x00000504u + (n) * 0x20u)
#define IPA_REG_SRC_RSRC_GRP_45(n)          (0x00000508u + (n) * 0x20u)
#define IPA_REG_DST_RSRC_GRP_01(n)          (0x00000600u + (n) * 0x20u)
#define IPA_REG_DST_RSRC_GRP_23(n)          (0x00000604u + (n) * 0x20u)
#define IPA_REG_DST_RSRC_GRP_45(n)          (0x00000608u + (n) * 0x20u)
#define IPA_REG_DST_RSRC_GRP_67(n)          (0x0000060Cu + (n) * 0x20u)
#define IPA_REG_ENDP_INIT_CFG(ep)           (0x00001008u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_NAT(ep)           (0x0000100Cu + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_HDR(ep)           (0x00001010u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_HDR_EXT(ep)       (0x00001014u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_HDR_META_MASK(ep) (0x00001018u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_MODE(ep)          (0x00001020u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_AGGR(ep)          (0x00001024u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_HOLB_EN(ep)       (0x0000102Cu + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_DEAGGR(ep)        (0x00001034u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_RSRC_GRP(ep)      (0x00001038u + (ep) * 0x80u)
#define IPA_REG_ENDP_INIT_SEQ(ep)           (0x0000103Cu + (ep) * 0x80u)
#define IPA_REG_ENDP_STATUS(ep)             (0x00001040u + (ep) * 0x80u)
#define IPA_REG_ENDP_FILTER_CACHE_CFG(ep)   (0x0000105Cu + (ep) * 0x80u)
#define IPA_REG_ENDP_ROUTER_CACHE_CFG(id)   (0x00001060u + (id) * 0x80u)
#define IPA_REG_IRQ_STTS                    0x0000C008u
#define IPA_REG_IRQ_EN                      0x0000C00Cu
#define IPA_REG_IRQ_CLR                     0x0000C010u

/* ---------------- GSI v5.0/v5.5 register offsets (EE=0, base 0x03E04000) ---------------- */
#define GSI_REG_INTER_EE_CH_IRQ_MSK         0x0000C01Cu
#define GSI_REG_INTER_EE_EV_IRQ_MSK         0x0000C028u
#define GSI_REG_CH_CNTXT_0(ch)              (0x00014000u + (ch) * 0x80u)
#define GSI_REG_CH_CNTXT_1(ch)              (0x00014004u + (ch) * 0x80u)
#define GSI_REG_CH_CNTXT_2(ch)              (0x00014008u + (ch) * 0x80u)
#define GSI_REG_CH_CNTXT_3(ch)              (0x0001400Cu + (ch) * 0x80u)
#define GSI_REG_CH_QOS(ch)                  (0x00014048u + (ch) * 0x80u)
#define GSI_REG_CH_SCRATCH_0(ch)            (0x0001404Cu + (ch) * 0x80u)
#define GSI_REG_CH_SCRATCH_1(ch)            (0x00014050u + (ch) * 0x80u)
#define GSI_REG_CH_SCRATCH_2(ch)            (0x00014054u + (ch) * 0x80u)
#define GSI_REG_CH_SCRATCH_3(ch)            (0x00014058u + (ch) * 0x80u)
#define GSI_REG_EV_CNTXT_0(ev)              (0x0001C000u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_1(ev)              (0x0001C004u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_2(ev)              (0x0001C008u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_3(ev)              (0x0001C00Cu + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_4(ev)              (0x0001C010u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_8(ev)              (0x0001C020u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_9(ev)              (0x0001C024u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_10(ev)             (0x0001C028u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_11(ev)             (0x0001C02Cu + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_12(ev)             (0x0001C030u + (ev) * 0x80u)
#define GSI_REG_EV_CNTXT_13(ev)             (0x0001C034u + (ev) * 0x80u)
#define GSI_REG_CH_DOORBELL_0(ch)           (0x00024000u + (ch) * 0x08u)
#define GSI_REG_EV_DOORBELL_0(ev)           (0x00024800u + (ev) * 0x08u)
#define GSI_REG_STATUS                      0x00025000u
#define GSI_REG_CH_CMD                      0x00025008u
#define GSI_REG_EV_CMD                      0x00025010u
#define GSI_REG_HW_PARAM_2                  0x00025040u
#define GSI_REG_HW_PARAM_4                  0x00025050u
#define GSI_REG_TYPE_IRQ_MSK                0x00025088u
#define GSI_REG_SRC_CH_IRQ_MSK              0x00025094u
#define GSI_REG_SRC_CH_IRQ_CLR              0x00025098u
#define GSI_REG_SRC_EV_IRQ_MSK              0x000250A0u
#define GSI_REG_SRC_EV_IRQ_CLR              0x000250A4u
#define GSI_REG_SRC_IEOB_IRQ_MSK            0x000250ACu
#define GSI_REG_SRC_IEOB_IRQ_CLR            0x000250B0u
#define GSI_REG_GLOB_IRQ_EN                 0x00025204u
#define GSI_REG_GLOB_IRQ_CLR                0x00025208u
#define GSI_REG_GSI_IRQ_EN                  0x00025210u
#define GSI_REG_GSI_IRQ_CLR                 0x00025214u
#define GSI_REG_INTSET                      0x00025220u
#define GSI_REG_ERROR_LOG                   0x00025240u
#define GSI_REG_ERROR_LOG_CLR               0x00025244u

/* SM8750 endpoint / channel assignments (ipa_data-sm8750.c) */
#define IPA_CH_AP_CMD_TX                    12u
#define IPA_EP_AP_CMD_TX                    14u
#define IPA_EV_AP_CMD_TX                    0u

#define IPA_CH_AP_LAN_RX                    14u
#define IPA_EP_AP_LAN_RX                    17u
#define IPA_EV_AP_LAN_RX                    1u

#define IPA_CH_AP_MODEM_TX                  11u
#define IPA_EP_AP_MODEM_TX                  2u
#define IPA_EV_AP_MODEM_TX                  2u

#define IPA_CH_AP_MODEM_RX                  1u
#define IPA_EP_AP_MODEM_RX                  24u
#define IPA_EV_AP_MODEM_RX                  3u

#define IPA_EP_MODEM_AP_TX                  12u
#define IPA_EP_MODEM_AP_RX                  22u
#define IPA_EP_MODEM_DL_NLO_TX              15u

#define IPA_FILTERED_BITMAP                 ((1ULL << IPA_EP_AP_MODEM_TX) | (1ULL << IPA_EP_MODEM_AP_TX) | (1ULL << IPA_EP_MODEM_DL_NLO_TX))

/* Ring and buffer sizes (256 * 16 = 4096 B = PAGE_SIZE -> naturally ring-size aligned!) */
#define IPA_RING_COUNT                      256u
#define IPA_RING_ELEM_SIZE                  16u
#define IPA_RING_BYTES                      (IPA_RING_COUNT * IPA_RING_ELEM_SIZE)
#define IPA_LAN_RX_BUFS                     16u
#define IPA_MODEM_RX_BUFS                   128u
#define IPA_MODEM_TX_BUFS                   128u
#define IPA_RX_BUF_SIZE                     DADA_MODEM_MAX_IPA_RX /* 8192 */
#define IPA_TX_BUF_SIZE                     DADA_MODEM_MAX_IPA_TX /* 4096 */
#define IPA_RX_QUEUE_SLOTS                  256u

/* GSI opcodes / states / TRE flags */
#define GSI_CH_TYPE_GPI                     2u
#define GSI_OP_ALLOC                        0x0u
#define GSI_OP_START                        0x1u
#define GSI_OP_STOP                         0x2u
#define GSI_OP_RESET                        0x9u
#define GSI_OP_DEALLOC                      0xAu
#define GSI_STATE_NOT_ALLOC                 0x0u
#define GSI_STATE_ALLOC                     0x1u
#define GSI_STATE_STARTED                   0x2u
#define GSI_STATE_STOPPED                   0x3u

#define GSI_RE_XFER                         0x2u
#define GSI_RE_IMMD_CMD                     0x3u
#define TRE_FLAG_CHAIN                      (1u << 0)
#define TRE_FLAG_IEOT                       (1u << 9)
#define TRE_FLAG_TYPE(t)                    (((ULONG)(t) & 0xFFu) << 16)

/* IPA immediate command opcodes */
#define IPA_CMD_V4_FILTER_INIT              0x03u
#define IPA_CMD_V6_FILTER_INIT              0x04u
#define IPA_CMD_V4_ROUTING_INIT             0x07u
#define IPA_CMD_V6_ROUTING_INIT             0x08u
#define IPA_CMD_HDR_INIT_LOCAL              0x09u
#define IPA_CMD_DMA_SHARED_MEM              0x13u

#define IPA_MEM_CANARY_VAL                  0xDEADBEEFu

#pragma pack(push, 1)
typedef struct {
    ULONGLONG Addr;
    USHORT LenOpcode;
    USHORT Reserved;
    ULONG Flags;
} GSI_TRE;

typedef struct {
    ULONGLONG XferPtr;
    USHORT Len;
    UCHAR Reserved1;
    UCHAR Code;
    USHORT Reserved2;
    UCHAR Type;
    UCHAR ChId;
} GSI_EVENT;

typedef struct {
    ULONGLONG HashRulesAddr;
    ULONGLONG Flags;
    ULONGLONG NhashRulesAddr;
} IPA_CMD_FLTRT_INIT;

typedef struct {
    ULONGLONG HdrTableAddr;
    ULONG Flags;
    ULONG Reserved;
} IPA_CMD_HDR_INIT;

typedef struct {
    USHORT ClearAfterRead;
    USHORT Size;
    USHORT LocalAddr;
    USHORT Flags;
    ULONGLONG SystemAddr;
} IPA_CMD_DMA_MEM;
#pragma pack(pop)

C_ASSERT(sizeof(GSI_TRE) == 16);
C_ASSERT(sizeof(GSI_EVENT) == 16);
C_ASSERT(sizeof(IPA_CMD_FLTRT_INIT) == 24);
C_ASSERT(sizeof(IPA_CMD_HDR_INIT) == 16);
C_ASSERT(sizeof(IPA_CMD_DMA_MEM) == 16);

typedef struct {
    ULONG ChId;
    ULONG EvId;
    ULONG EpId;
    ULONG TlvCount;
    BOOLEAN TowardIpa;
    BOOLEAN IsCommand;
    GSI_TRE *TreVirt;
    ULONGLONG TrePhys;
    ULONG TreIdx;
    GSI_EVENT *EvVirt;
    ULONGLONG EvPhys;
    ULONG EvIdx;
} IPA_GSI_CHAN;

typedef struct {
    ULONG Length;
    UCHAR Data[DADA_MODEM_MAX_IPA_RX];
} IPA_RX_QSLOT;

static struct {
    WDFDEVICE Device;
    BOOLEAN LockInit;
    KSPIN_LOCK TxLock;
    KSPIN_LOCK RxLock;
    KEVENT RxEvent;
    KEVENT WakeEvent;
    volatile LONG Busy;
    volatile LONG Stopping;
    volatile LONG64 LastActivityTime;
    PKTHREAD PollThread;

    BOOLEAN Started;
    BOOLEAN DataEnabled;
    ULONG LastStep;
    NTSTATUS LastStatus;
    LONG LastScmRet;
    ULONG SmmuReady;
    ULONG SmmuReason;
    ULONG SmmuS2cr;
    ULONG Ip0Vote;
    ULONG LastIpaIrqStts;
    ULONG MemOffset;
    ULONG MemSize;
    ULONGLONG Smem497Phys;

    PUCHAR Reg;
    PUCHAR Sram;
    PUCHAR Gsi;

    /* Coherent DMA helper allocations (<4GB MmNonCached) */
    PUCHAR ZeroVirt;
    ULONGLONG ZeroPhys;
    PUCHAR TableVirt;
    ULONGLONG TablePhys;
    PUCHAR CmdPayloadVirt;
    ULONGLONG CmdPayloadPhys;

    /* Channel rings */
    IPA_GSI_CHAN ChCmdTx;
    IPA_GSI_CHAN ChLanRx;
    IPA_GSI_CHAN ChModemTx;
    IPA_GSI_CHAN ChModemRx;

    /* Contiguous DMA buffer pools */
    PUCHAR LanRxPoolVirt;
    ULONGLONG LanRxPoolPhys;
    ULONG LanRxBufForTre[IPA_RING_COUNT];

    PUCHAR ModemRxPoolVirt;
    ULONGLONG ModemRxPoolPhys;
    ULONG ModemRxBufForTre[IPA_RING_COUNT];

    PUCHAR ModemTxPoolVirt;
    ULONGLONG ModemTxPoolPhys;
    ULONG ModemTxNextBuf;
    ULONG ModemTxInFlight;

    /* Polled RX delivery ring */
    IPA_RX_QSLOT *RxQueue;
    ULONG RxHead;
    ULONG RxTail;
    ULONG RxCount;

    ULONG TxPackets;
    ULONG TxCompleted;
    ULONG RxPackets;
    ULONG RxDropped;
    ULONG LanRxPackets;
} gIpa;

static __forceinline ULONG IpaRd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}
static __forceinline VOID IpaWr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID IpaSleepMs(ULONG ms) {
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static PUCHAR IpaAllocDma(ULONG bytes, ULONGLONG *phys_out) {
    PHYSICAL_ADDRESS low = { .QuadPart = 0 };
    PHYSICAL_ADDRESS high = { .QuadPart = 0xFFFFFFFFULL };
    PHYSICAL_ADDRESS boundary = { .QuadPart = 0 };
    PUCHAR p = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(bytes, low, high, boundary, MmNonCached);
    if (!p) return NULL;
    RtlZeroMemory(p, bytes);
    KeMemoryBarrier();
    *phys_out = (ULONGLONG)MmGetPhysicalAddress(p).QuadPart;
    return p;
}

static VOID IpaFreeDma(PUCHAR *virt, ULONG bytes) {
    if (*virt) {
        MmFreeContiguousMemorySpecifyCache(*virt, bytes, MmNonCached);
        *virt = NULL;
    }
}

static VOID IpaEnsureLocks(VOID) {
    if (!gIpa.LockInit) {
        KeInitializeSpinLock(&gIpa.TxLock);
        KeInitializeSpinLock(&gIpa.RxLock);
        KeInitializeEvent(&gIpa.RxEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&gIpa.WakeEvent, SynchronizationEvent, FALSE);
        gIpa.LockInit = TRUE;
    }
}

/* Request Apps SMMU bypass routing for IPA SIDs {0x4A0, 0x4A2} via standalone \Device\DadaSmmu. */
static NTSTATUS EnsureIpaSmmuMapped(VOID) {
    if (gIpa.SmmuReady) return STATUS_SUCCESS;
    if (!gIpa.Device) return STATUS_DEVICE_NOT_READY;

    WDFIOTARGET target = NULL;
    NTSTATUS st = WdfIoTargetCreate(gIpa.Device, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(st)) return st;

    DECLARE_CONST_UNICODE_STRING(name, DADA_SMMU_DEVICE_NT_PATH);
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;

    for (ULONG attempt = 0; attempt < 10u; attempt++) {
        st = WdfIoTargetOpen(target, &open_params);
        if (NT_SUCCESS(st)) break;
        if (st != STATUS_OBJECT_NAME_NOT_FOUND && st != STATUS_NO_SUCH_DEVICE) break;
        IpaSleepMs(100);
    }
    if (NT_SUCCESS(st)) {
        DADA_SMMU_MAP_REQ req;
        DADA_SMMU_MAP_REPLY rep;
        RtlZeroMemory(&req, sizeof(req));
        RtlZeroMemory(&rep, sizeof(rep));
        req.size = sizeof(req);
        req.version = DADA_SMMU_BROKER_VERSION;
        req.client_tag = 0x20415049u; /* "IPA " */
        req.count = 2u;
        req.ids[0] = DADA_IPA_SMMU_SID_0;
        req.ids[1] = DADA_IPA_SMMU_SID_1;
        req.masks[0] = 0u;
        req.masks[1] = 0u;

        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));

        st = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_MAP_STREAMS_IOCTL,
                                               &in_desc, &out_desc, &opts, NULL);
        gIpa.SmmuReason = rep.route_reason;
        gIpa.SmmuS2cr = rep.s2cr;
        if (NT_SUCCESS(st) && rep.route_reason == DSB_OK) {
            gIpa.SmmuReady = 1u;
        } else if (NT_SUCCESS(st)) {
            st = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    return st;
}

/* ---------------- GSI v5.5 polled helpers ---------------- */
static ULONG GsiEvState(ULONG ev) {
    return (IpaRd32(gIpa.Gsi, GSI_REG_EV_CNTXT_0(ev)) >> 20) & 0xFu;
}

static ULONG GsiChState(ULONG ch) {
    return (IpaRd32(gIpa.Gsi, GSI_REG_CH_CNTXT_0(ch)) >> 20) & 0xFu;
}

static VOID GsiEvDoorbell(IPA_GSI_CHAN *c, ULONG next_idx) {
    c->EvIdx = next_idx;
    ULONG prev = (next_idx - 1u) % IPA_RING_COUNT;
    ULONG val = (ULONG)c->EvPhys + prev * IPA_RING_ELEM_SIZE;
    IpaWr32(gIpa.Gsi, GSI_REG_EV_DOORBELL_0(c->EvId), val);
}

static VOID GsiChDoorbell(IPA_GSI_CHAN *c) {
    ULONG val = (ULONG)c->TrePhys + (c->TreIdx % IPA_RING_COUNT) * IPA_RING_ELEM_SIZE;
    KeMemoryBarrier();
    IpaWr32(gIpa.Gsi, GSI_REG_CH_DOORBELL_0(c->ChId), val);
}

static NTSTATUS GsiEvCmdWait(ULONG ev, ULONG op, ULONG want_state) {
    IpaWr32(gIpa.Gsi, GSI_REG_SRC_EV_IRQ_CLR, 0xFFFFFFFFu);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CMD, (ev & 0xFFu) | ((op & 0xFFu) << 24));
    for (ULONG i = 0; i < 200u; i++) {
        if (GsiEvState(ev) == want_state) return STATUS_SUCCESS;
        KeStallExecutionProcessor(250);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS GsiChCmdWait(ULONG ch, ULONG op, ULONG want_state) {
    IpaWr32(gIpa.Gsi, GSI_REG_SRC_CH_IRQ_CLR, 0xFFFFFFFFu);
    IpaWr32(gIpa.Gsi, GSI_REG_CH_CMD, (ch & 0xFFu) | ((op & 0xFFu) << 24));
    for (ULONG i = 0; i < 200u; i++) {
        if (GsiChState(ch) == want_state) return STATUS_SUCCESS;
        KeStallExecutionProcessor(250);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS GsiSetupChannel(IPA_GSI_CHAN *c, ULONG ch_id, ULONG ev_id, ULONG ep_id,
                                ULONG tlv_count, BOOLEAN toward_ipa, BOOLEAN is_cmd) {
    RtlZeroMemory(c, sizeof(*c));
    c->ChId = ch_id;
    c->EvId = ev_id;
    c->EpId = ep_id;
    c->TlvCount = tlv_count;
    c->TowardIpa = toward_ipa;
    c->IsCommand = is_cmd;

    c->TreVirt = (GSI_TRE *)IpaAllocDma(IPA_RING_BYTES, &c->TrePhys);
    c->EvVirt  = (GSI_EVENT *)IpaAllocDma(IPA_RING_BYTES, &c->EvPhys);
    if (!c->TreVirt || !c->EvVirt) return STATUS_INSUFFICIENT_RESOURCES;

    /* 1. Allocate & program event ring */
    ULONG ev_st = GsiEvState(ev_id);
    if (ev_st == GSI_STATE_NOT_ALLOC) {
        NTSTATUS st = GsiEvCmdWait(ev_id, GSI_OP_ALLOC, GSI_STATE_ALLOC);
        if (!NT_SUCCESS(st)) return st;
    } else if (ev_st != GSI_STATE_ALLOC) {
        NTSTATUS st = GsiEvCmdWait(ev_id, GSI_OP_RESET, GSI_STATE_ALLOC);
        if (!NT_SUCCESS(st)) return st;
    }

    /* EV_CH_E_CNTXT_0: CHTYPE=GPI(2) | INTYPE=1(bit7) | ELEMENT_SIZE=16(bits31:24) */
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_0(ev_id),
            GSI_CH_TYPE_GPI | (1u << 7) | (IPA_RING_ELEM_SIZE << 24));
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_1(ev_id), IPA_RING_BYTES);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_2(ev_id), (ULONG)c->EvPhys);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_3(ev_id), (ULONG)(c->EvPhys >> 32));
    /* Moderation: 1ms (32 ticks @ 32kHz), MODC=1 */
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_8(ev_id), 32u | (1u << 16));
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_9(ev_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_10(ev_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_11(ev_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_12(ev_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_EV_CNTXT_13(ev_id), 0u);
    GsiEvDoorbell(c, 0u);

    /* 2. Allocate & program channel */
    ULONG ch_st = GsiChState(ch_id);
    if (ch_st == GSI_STATE_NOT_ALLOC) {
        NTSTATUS st = GsiChCmdWait(ch_id, GSI_OP_ALLOC, GSI_STATE_ALLOC);
        if (!NT_SUCCESS(st)) return st;
    } else if (ch_st == GSI_STATE_STARTED) {
        (VOID)GsiChCmdWait(ch_id, GSI_OP_STOP, GSI_STATE_STOPPED);
        IpaSleepMs(2);
        NTSTATUS st = GsiChCmdWait(ch_id, GSI_OP_RESET, GSI_STATE_ALLOC);
        if (!NT_SUCCESS(st)) return st;
    } else if (ch_st != GSI_STATE_ALLOC) {
        IpaSleepMs(2);
        NTSTATUS st = GsiChCmdWait(ch_id, GSI_OP_RESET, GSI_STATE_ALLOC);
        if (!NT_SUCCESS(st)) return st;
    }

    /* CH_C_CNTXT_0: CHTYPE=GPI(2) | DIR(bit7) | ELEMENT_SIZE=16(bits31:24) */
    ULONG c0 = GSI_CH_TYPE_GPI | (toward_ipa ? (1u << 7) : 0u) | (IPA_RING_ELEM_SIZE << 24);
    IpaWr32(gIpa.Gsi, GSI_REG_CH_CNTXT_0(ch_id), c0);
    /* CH_C_CNTXT_1: CH_R_LENGTH(23:0) | CH_ERINDEX(31:24) */
    IpaWr32(gIpa.Gsi, GSI_REG_CH_CNTXT_1(ch_id), IPA_RING_BYTES | ((ev_id & 0xFFu) << 24));
    IpaWr32(gIpa.Gsi, GSI_REG_CH_CNTXT_2(ch_id), (ULONG)c->TrePhys);
    IpaWr32(gIpa.Gsi, GSI_REG_CH_CNTXT_3(ch_id), (ULONG)(c->TrePhys >> 32));

    /* CH_C_QOS: command gets WRR_WEIGHT=15, non-command gets PREFETCH_MODE=ESCAPE_BUF_ONLY(1), all get DB_IN_BYTES */
    ULONG qos = (1u << 24); /* DB_IN_BYTES */
    if (is_cmd) qos |= 0xFu;
    else qos |= (1u << 10); /* ESCAPE_BUF_ONLY */
    IpaWr32(gIpa.Gsi, GSI_REG_CH_QOS(ch_id), qos);

    /* GPI scratch: word3 high16 = tlv_count*16, word4 high16 = 2*16 (preserve low16) */
    IpaWr32(gIpa.Gsi, GSI_REG_CH_SCRATCH_0(ch_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_CH_SCRATCH_1(ch_id), 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_CH_SCRATCH_2(ch_id), ((tlv_count * IPA_RING_ELEM_SIZE) & 0xFFFFu) << 16);
    ULONG s3 = IpaRd32(gIpa.Gsi, GSI_REG_CH_SCRATCH_3(ch_id));
    IpaWr32(gIpa.Gsi, GSI_REG_CH_SCRATCH_3(ch_id), ((2u * IPA_RING_ELEM_SIZE) << 16) | (s3 & 0xFFFFu));
    return STATUS_SUCCESS;
}

static NTSTATUS GsiCmdCommitAndWait(IPA_GSI_CHAN *c, ULONG count) {
    ULONG start_ev = c->EvIdx % IPA_RING_COUNT;
    GsiChDoorbell(c);
    for (ULONG i = 0; i < 400u; i++) {
        ULONG rp = IpaRd32(gIpa.Gsi, GSI_REG_EV_CNTXT_4(c->EvId));
        ULONG hw_idx = (rp - (ULONG)c->EvPhys) / IPA_RING_ELEM_SIZE;
        if (hw_idx < IPA_RING_COUNT && hw_idx != start_ev) {
            GsiEvDoorbell(c, hw_idx);
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(250);
    }
    UNREFERENCED_PARAMETER(count);
    return STATUS_IO_TIMEOUT;
}

static VOID GsiPushCmdTre(IPA_GSI_CHAN *c, ULONGLONG payload_phys, USHORT opcode, BOOLEAN last) {
    GSI_TRE *t = &c->TreVirt[c->TreIdx % IPA_RING_COUNT];
    t->Addr = payload_phys;
    t->LenOpcode = opcode;
    t->Reserved = 0u;
    t->Flags = TRE_FLAG_TYPE(GSI_RE_IMMD_CMD) | (last ? TRE_FLAG_IEOT : TRE_FLAG_CHAIN);
    c->TreIdx++;
}

/* ---------------- IPA v5.5 SM8750 hardware configuration ---------------- */
typedef struct {
    ULONG Offset;
    ULONG Size;
    ULONG CanaryCount;
} IPA_MEM_REGION;

/* Exact SM8750 SRAM layout from ipa_data-sm8750.c */
static const IPA_MEM_REGION kSm8750Mem[] = {
    { 0x0000u, 0x1000u, 0u }, /* UC_EVENT_RING */
    { 0x1000u, 0x0080u, 0u }, /* UC_SHARED */
    { 0x1080u, 0x0200u, 0u }, /* UC_INFO */
    { 0x1288u, 0x0078u, 2u }, /* V4_FILTER_HASHED */
    { 0x1308u, 0x0078u, 2u }, /* V4_FILTER */
    { 0x1388u, 0x0078u, 2u }, /* V6_FILTER_HASHED */
    { 0x1408u, 0x0078u, 2u }, /* V6_FILTER */
    { 0x1488u, 0x0098u, 2u }, /* V4_ROUTE_HASHED */
    { 0x1528u, 0x0098u, 2u }, /* V4_ROUTE */
    { 0x15C8u, 0x0098u, 2u }, /* V6_ROUTE_HASHED */
    { 0x1668u, 0x0098u, 2u }, /* V6_ROUTE */
    { 0x1708u, 0x0240u, 2u }, /* MODEM_HEADER */
    { 0x1948u, 0x01E0u, 0u }, /* AP_HEADER */
    { 0x1B40u, 0x0B20u, 2u }, /* MODEM_PROC_CTX */
    { 0x2660u, 0x0200u, 0u }, /* AP_PROC_CTX */
    { 0x2868u, 0x0060u, 2u }, /* STATS_QUOTA_MODEM */
    { 0x28C8u, 0x0048u, 0u }, /* STATS_QUOTA_AP */
    { 0x2910u, 0x03C0u, 0u }, /* STATS_TETHERING */
    { 0x2CD0u, 0x0C40u, 0u }, /* STATS_FILTER_ROUTE */
    { 0x3910u, 0x0020u, 0u }, /* STATS_DROP */
    { 0x3938u, 0x0D48u, 2u }, /* MODEM */
    { 0x4680u, 0x0900u, 0u }, /* NAT_TABLE */
    { 0x4F88u, 0x0050u, 2u }, /* PDN_CONFIG */
};

static ULONG PackRsrcLimits(ULONG xmin, ULONG xmax, ULONG ymin, ULONG ymax) {
    return (xmin & 0x3Fu) | ((xmax & 0x3Fu) << 8) | ((ymin & 0x3Fu) << 16) | ((ymax & 0x3Fu) << 24);
}

static VOID IpaConfigureResources(VOID) {
    /* Source resource groups 0..5 (5 resource types) from ipa_data-sm8750.c */
    static const ULONG kSrc[5][3] = {
        /* 0: PKT_CONTEXTS */     { (3u | (9u << 8) | (4u << 16) | (10u << 24)), 0u, (1u | (63u << 8) | (0u << 16) | (63u << 24)) },
        /* 1: DESC_LISTS */       { (9u | (9u << 8) | (12u << 16) | (12u << 24)), 0u, (10u | (10u << 8)) },
        /* 2: DESC_BUFF */        { (9u | (9u << 8) | (24u << 16) | (24u << 24)), 0u, (20u | (20u << 8)) },
        /* 3: HPS_DMARS */        { (0u | (63u << 8) | (0u << 16) | (63u << 24)), 0u, (1u | (63u << 8) | (0u << 16) | (63u << 24)) },
        /* 4: ACK_ENTRIES */      { (22u | (22u << 8) | (16u << 16) | (16u << 24)), 0u, (16u | (16u << 8)) },
    };
    for (ULONG i = 0; i < 5u; i++) {
        IpaWr32(gIpa.Reg, IPA_REG_SRC_RSRC_GRP_01(i), kSrc[i][0]);
        IpaWr32(gIpa.Reg, IPA_REG_SRC_RSRC_GRP_23(i), kSrc[i][1]);
        IpaWr32(gIpa.Reg, IPA_REG_SRC_RSRC_GRP_45(i), kSrc[i][2]);
    }

    /* Destination resource groups 0..6 (3 resource types) from ipa_data-sm8750.c */
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_01(0), PackRsrcLimits(6u, 6u, 5u, 5u));
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_23(0), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_45(0), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_67(0), PackRsrcLimits(39u, 39u, 0u, 0u));

    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_01(1), PackRsrcLimits(0u, 3u, 0u, 3u));
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_23(1), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_45(1), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_67(1), 0u);

    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_01(2), PackRsrcLimits(0u, 63u, 0u, 63u));
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_23(2), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_45(2), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_DST_RSRC_GRP_67(2), 0u);
}

static VOID IpaConfigureHardware(VOID) {
    /* COMP_CFG: disable multi-inorder rd/wr */
    ULONG comp = IpaRd32(gIpa.Reg, IPA_REG_COMP_CFG);
    comp |= (1u << 7) | (1u << 8);
    IpaWr32(gIpa.Reg, IPA_REG_COMP_CFG, comp);

    /* QSB limits: DDR(0) max_reads=12, PCIe(1) max_reads=8, writes=0 */
    IpaWr32(gIpa.Reg, IPA_REG_QSB_MAX_WRITES, 0u);
    IpaWr32(gIpa.Reg, IPA_REG_QSB_MAX_READS, 12u | (8u << 4));

    /* Qtime timers (19.2 MHz / 192 = 100 kHz; gran 0=100us, 1=1ms, 2=10ms, 3=10ms) */
    IpaWr32(gIpa.Reg, IPA_REG_TIMERS_XO_CLK_DIV_CFG, 0u);
    IpaWr32(gIpa.Reg, IPA_REG_QTIME_TIMESTAMP_CFG, (14u << 8) | (24u << 16));
    IpaWr32(gIpa.Reg, IPA_REG_TIMERS_PULSE_GRAN_CFG, 3u | (4u << 3) | (5u << 6) | (5u << 9));
    IpaWr32(gIpa.Reg, IPA_REG_TIMERS_XO_CLK_DIV_CFG, 191u);
    IpaWr32(gIpa.Reg, IPA_REG_TIMERS_XO_CLK_DIV_CFG, 191u | (1u << 31));

    /* Dynamic clock division debounce = 256 */
    IpaWr32(gIpa.Reg, IPA_REG_IDLE_INDICATION_CFG, 256u);

    /* Shared memory offset/size + canary markers */
    ULONG smem_reg = IpaRd32(gIpa.Reg, IPA_REG_SHARED_MEM_SIZE);
    gIpa.MemOffset = 8u * ((smem_reg >> 16) & 0xFFFFu);
    gIpa.MemSize   = 8u * (smem_reg & 0xFFFFu);

    for (ULONG i = 0; i < RTL_NUMBER_OF(kSm8750Mem); i++) {
        for (ULONG c = 1; c <= kSm8750Mem[i].CanaryCount; c++) {
            ULONG off = gIpa.MemOffset + kSm8750Mem[i].Offset - c * 4u;
            if (off + 4u <= DADA_IPA_MEM_SIZE) {
                IpaWr32(gIpa.Sram, off, IPA_MEM_CANARY_VAL);
            }
        }
    }

    IpaConfigureResources();

    /* Zero filter/router cache tuple registers for filtered EPs & all 19 route slots */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_FILTER_CACHE_CFG(IPA_EP_AP_MODEM_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_FILTER_CACHE_CFG(IPA_EP_MODEM_AP_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_FILTER_CACHE_CFG(IPA_EP_MODEM_DL_NLO_TX), 0u);
    for (ULONG r = 0; r < 19u; r++) {
        IpaWr32(gIpa.Reg, IPA_REG_ENDP_ROUTER_CACHE_CFG(r), 0u);
    }
}

static VOID IpaProgramEndpoints(VOID) {
    /* 1. AP_COMMAND_TX (ep 14): DMA -> AP_LAN_RX (ep 17), SEQ_DMA */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_CFG(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_NAT(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_EXT(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_MODE(IPA_EP_AP_CMD_TX), 3u | (IPA_EP_AP_LAN_RX << 4));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_AGGR(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_DEAGGR(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_RSRC_GRP(IPA_EP_AP_CMD_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_SEQ(IPA_EP_AP_CMD_TX), 0x00u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_STATUS(IPA_EP_AP_CMD_TX), 0u);

    /* 2. AP_LAN_RX (ep 17): aggregation 6KB/500us, pad_align=2 (4B), status enabled */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_CFG(IPA_EP_AP_LAN_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR(IPA_EP_AP_LAN_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_EXT(IPA_EP_AP_LAN_RX), 2u << 10);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_META_MASK(IPA_EP_AP_LAN_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_AGGR(IPA_EP_AP_LAN_RX),
            1u | (4u << 2) | (6u << 5) | (5u << 12));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HOLB_EN(IPA_EP_AP_LAN_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_RSRC_GRP(IPA_EP_AP_LAN_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_STATUS(IPA_EP_AP_LAN_RX), 1u);

    /* 3. AP_MODEM_TX (ep 2): QMAP v5 (8B hdr), inline checksum, status -> MODEM_AP_RX (ep 22) */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_CFG(IPA_EP_AP_MODEM_TX), (1u << 1) | (1u << 3));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_NAT(IPA_EP_AP_MODEM_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR(IPA_EP_AP_MODEM_TX), 8u | (1u << 6));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_EXT(IPA_EP_AP_MODEM_TX), 1u); /* big-endian */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_MODE(IPA_EP_AP_MODEM_TX), 0u); /* BASIC */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_AGGR(IPA_EP_AP_MODEM_TX), 0u); /* BYPASS */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_DEAGGR(IPA_EP_AP_MODEM_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_RSRC_GRP(IPA_EP_AP_MODEM_TX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_SEQ(IPA_EP_AP_MODEM_TX), 0x04u); /* 2_PASS_SKIP_LAST_UC */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_STATUS(IPA_EP_AP_MODEM_TX), 1u | (IPA_EP_MODEM_AP_RX << 1));

    /* 4. AP_MODEM_RX (ep 24): QMAP v5 (8B hdr), inline checksum, aggr 7KB/200us + SW_EOF */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_CFG(IPA_EP_AP_MODEM_RX), (1u << 1));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR(IPA_EP_AP_MODEM_RX),
            8u | (1u << 6) | (1u << 7) | (1u << 19) | (2u << 20));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_EXT(IPA_EP_AP_MODEM_RX),
            1u | (1u << 1) | (1u << 3));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HDR_META_MASK(IPA_EP_AP_MODEM_RX), 0xFF000000u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_AGGR(IPA_EP_AP_MODEM_RX),
            1u | (4u << 2) | (7u << 5) | (2u << 12) | (1u << 23));
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_HOLB_EN(IPA_EP_AP_MODEM_RX), 0u);
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_INIT_RSRC_GRP(IPA_EP_AP_MODEM_RX), 1u); /* DST_DL */
    IpaWr32(gIpa.Reg, IPA_REG_ENDP_STATUS(IPA_EP_AP_MODEM_RX), 0u);
}

static NTSTATUS IpaMemAndTablesSetup(VOID) {
    /* Transaction 1 (4 TREs): HDR_INIT_LOCAL + zero MODEM_PROC_CTX, AP_PROC_CTX, MODEM */
    PUCHAR pbase = gIpa.CmdPayloadVirt;
    ULONGLONG pphys = gIpa.CmdPayloadPhys;
    RtlZeroMemory(pbase, PAGE_SIZE);

    IPA_CMD_HDR_INIT *hdr = (IPA_CMD_HDR_INIT *)(pbase + 0u);
    hdr->HdrTableAddr = gIpa.ZeroPhys;
    ULONG hdr_off = gIpa.MemOffset + 0x1708u;
    ULONG hdr_sz = 0x240u + 0x1E0u;
    hdr->Flags = (hdr_sz & 0xFFFu) | ((hdr_off & 0xFFFFu) << 12);

    static const struct { ULONG Off; USHORT Sz; } kZeroRegs[3] = {
        { 0x1B40u, 0x0B20u }, /* MODEM_PROC_CTX */
        { 0x2660u, 0x0200u }, /* AP_PROC_CTX */
        { 0x3938u, 0x0D48u }, /* MODEM */
    };
    GsiPushCmdTre(&gIpa.ChCmdTx, pphys + 0u, IPA_CMD_HDR_INIT_LOCAL, FALSE);
    for (ULONG i = 0; i < 3u; i++) {
        ULONG slot_off = (i + 1u) * 64u;
        IPA_CMD_DMA_MEM *dma = (IPA_CMD_DMA_MEM *)(pbase + slot_off);
        dma->ClearAfterRead = 0u;
        dma->Size = kZeroRegs[i].Sz;
        dma->LocalAddr = (USHORT)(gIpa.MemOffset + kZeroRegs[i].Off);
        dma->Flags = 0u; /* toward IPA */
        dma->SystemAddr = gIpa.ZeroPhys;
        GsiPushCmdTre(&gIpa.ChCmdTx, pphys + slot_off, IPA_CMD_DMA_SHARED_MEM, i == 2u);
    }
    NTSTATUS st = GsiCmdCommitAndWait(&gIpa.ChCmdTx, 4u);
    if (!NT_SUCCESS(st)) return st;

    /* Program LOCAL_PKT_PROC_CNTXT = mem_offset + MODEM_PROC_CTX(0x1B40) */
    IpaWr32(gIpa.Reg, IPA_REG_LOCAL_PKT_PROC_CNTXT, (gIpa.MemOffset + 0x1B40u) & 0x3FFFFu);

    /* Build shared zero-rule / filter-bitmap / route table coherent buffer (128B aligned) */
    ULONGLONG *tbl = (ULONGLONG *)gIpa.TableVirt;
    tbl[0] = 0ULL;                    /* zero rule */
    tbl[1] = IPA_FILTERED_BITMAP;     /* filter bitmap (no shift for IPA v5.0+) */
    for (ULONG i = 0; i < 24u; i++) tbl[2u + i] = gIpa.TablePhys;
    KeMemoryBarrier();

    /* Transaction 2 (8 TREs): V4/V6 routing + V4/V6 filter + zero filter tails */
    RtlZeroMemory(pbase, PAGE_SIZE);
    ULONG slot = 0u;

    /* Helper lambda-style encoding for table_init:
     * Route tables: 19 entries (0x98 B), addr = TablePhys + 16 (first zero-rule ptr)
     * Filter tables: 1 + 3 = 4 entries (0x20 B), addr = TablePhys + 8 (bitmap + 3 zero-rule ptrs); tail = 0x78 - 0x20 = 0x58 */
    static const struct { USHORT Op; ULONG NhOff; ULONG HOff; USHORT Sz; ULONGLONG TblOff; } kTbls[4] = {
        { IPA_CMD_V4_ROUTING_INIT, 0x1528u, 0x1488u, 0x0098u, 16ULL },
        { IPA_CMD_V6_ROUTING_INIT, 0x1668u, 0x15C8u, 0x0098u, 16ULL },
        { IPA_CMD_V4_FILTER_INIT,  0x1308u, 0x1288u, 0x0020u,  8ULL },
        { IPA_CMD_V6_FILTER_INIT,  0x1408u, 0x1388u, 0x0020u,  8ULL },
    };
    for (ULONG i = 0; i < 4u; i++) {
        ULONG soff = slot * 64u;
        IPA_CMD_FLTRT_INIT *fi = (IPA_CMD_FLTRT_INIT *)(pbase + soff);
        ULONGLONG nho = (ULONGLONG)(gIpa.MemOffset + kTbls[i].NhOff);
        ULONGLONG ho  = (ULONGLONG)(gIpa.MemOffset + kTbls[i].HOff);
        ULONGLONG sz  = (ULONGLONG)kTbls[i].Sz;
        fi->HashRulesAddr = gIpa.TablePhys + kTbls[i].TblOff;
        fi->NhashRulesAddr = gIpa.TablePhys + kTbls[i].TblOff;
        fi->Flags = (sz & 0xFFFULL) | ((ho & 0xFFFFULL) << 12) |
                    ((sz & 0xFFFULL) << 28) | ((nho & 0xFFFFULL) << 40);
        GsiPushCmdTre(&gIpa.ChCmdTx, pphys + soff, kTbls[i].Op, FALSE);
        slot++;

        if (i >= 2u) {
            /* Zero unused tail (0x58 bytes) of non-hashed and hashed filter tables */
            ULONG z1 = slot * 64u;
            IPA_CMD_DMA_MEM *d1 = (IPA_CMD_DMA_MEM *)(pbase + z1);
            d1->Size = 0x58u;
            d1->LocalAddr = (USHORT)(gIpa.MemOffset + kTbls[i].NhOff + 0x20u);
            d1->SystemAddr = gIpa.ZeroPhys;
            GsiPushCmdTre(&gIpa.ChCmdTx, pphys + z1, IPA_CMD_DMA_SHARED_MEM, FALSE);
            slot++;

            ULONG z2 = slot * 64u;
            IPA_CMD_DMA_MEM *d2 = (IPA_CMD_DMA_MEM *)(pbase + z2);
            d2->Size = 0x58u;
            d2->LocalAddr = (USHORT)(gIpa.MemOffset + kTbls[i].HOff + 0x20u);
            d2->SystemAddr = gIpa.ZeroPhys;
            GsiPushCmdTre(&gIpa.ChCmdTx, pphys + z2, IPA_CMD_DMA_SHARED_MEM, i == 3u);
            slot++;
        }
    }
    return GsiCmdCommitAndWait(&gIpa.ChCmdTx, slot);
}

static VOID IpaSubmitRxBuf(IPA_GSI_CHAN *c, ULONGLONG pool_phys, ULONG *tre_map, ULONG buf_idx) {
    ULONG tre_slot = c->TreIdx % IPA_RING_COUNT;
    GSI_TRE *t = &c->TreVirt[tre_slot];
    t->Addr = pool_phys + (ULONGLONG)buf_idx * IPA_RX_BUF_SIZE;
    t->LenOpcode = (USHORT)IPA_RX_BUF_SIZE;
    t->Reserved = 0u;
    t->Flags = TRE_FLAG_TYPE(GSI_RE_XFER) | TRE_FLAG_IEOT;
    tre_map[tre_slot] = buf_idx;
    c->TreIdx++;
}

static ULONG IpaPollChannelRx(IPA_GSI_CHAN *c, PUCHAR pool_virt, ULONGLONG pool_phys,
                              ULONG *tre_map, BOOLEAN is_modem_rx) {
    ULONG rp = IpaRd32(gIpa.Gsi, GSI_REG_EV_CNTXT_4(c->EvId));
    ULONG hw_idx = (rp - (ULONG)c->EvPhys) / IPA_RING_ELEM_SIZE;
    if (hw_idx >= IPA_RING_COUNT || hw_idx == (c->EvIdx % IPA_RING_COUNT)) return 0u;

    ULONG idx = c->EvIdx % IPA_RING_COUNT;
    ULONG reposted = 0u;
    BOOLEAN wake_rx = FALSE;
    while (idx != hw_idx) {
        KeMemoryBarrier();
        GSI_EVENT ev = c->EvVirt[idx];
        ULONG tre_slot = ((ULONG)ev.XferPtr - (ULONG)c->TrePhys) / IPA_RING_ELEM_SIZE;
        if (tre_slot < IPA_RING_COUNT) {
            ULONG buf_idx = tre_map[tre_slot];
            ULONG len = ev.Len;
            if (is_modem_rx) {
                if (len > 0u && len <= DADA_MODEM_MAX_IPA_RX && gIpa.RxQueue) {
                    KIRQL irql;
                    KeAcquireSpinLock(&gIpa.RxLock, &irql);
                    gIpa.RxPackets++;
                    if (gIpa.RxCount < IPA_RX_QUEUE_SLOTS) {
                        IPA_RX_QSLOT *s = &gIpa.RxQueue[gIpa.RxHead];
                        s->Length = len;
                        RtlCopyMemory(s->Data, pool_virt + (SIZE_T)buf_idx * IPA_RX_BUF_SIZE, len);
                        gIpa.RxHead = (gIpa.RxHead + 1u) % IPA_RX_QUEUE_SLOTS;
                        gIpa.RxCount++;
                        wake_rx = TRUE;
                    } else {
                        gIpa.RxDropped++;
                    }
                    KeReleaseSpinLock(&gIpa.RxLock, irql);
                }
            } else {
                gIpa.LanRxPackets++;
            }
            IpaSubmitRxBuf(c, pool_phys, tre_map, buf_idx);
            reposted++;
        }
        idx = (idx + 1u) % IPA_RING_COUNT;
    }
    GsiEvDoorbell(c, hw_idx);
    if (reposted > 0u) GsiChDoorbell(c);
    if (wake_rx) KeSetEvent(&gIpa.RxEvent, IO_NO_INCREMENT, FALSE);
    return reposted;
}

static ULONG IpaPollModemTxCompletions(VOID) {
    IPA_GSI_CHAN *c = &gIpa.ChModemTx;
    ULONG done = 0u;
    KIRQL irql;
    KeAcquireSpinLock(&gIpa.TxLock, &irql);
    ULONG rp = IpaRd32(gIpa.Gsi, GSI_REG_EV_CNTXT_4(c->EvId));
    ULONG hw_idx = (rp - (ULONG)c->EvPhys) / IPA_RING_ELEM_SIZE;
    ULONG idx = c->EvIdx % IPA_RING_COUNT;
    if (hw_idx < IPA_RING_COUNT && hw_idx != idx) {
        while (idx != hw_idx) {
            gIpa.TxCompleted++;
            if (gIpa.ModemTxInFlight > 0u) gIpa.ModemTxInFlight--;
            done++;
            idx = (idx + 1u) % IPA_RING_COUNT;
        }
        GsiEvDoorbell(c, hw_idx);
    }
    KeReleaseSpinLock(&gIpa.TxLock, irql);
    return done;
}

static VOID IpaPollThreadFn(PVOID ctx) {
    UNREFERENCED_PARAMETER(ctx);
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);

    ULONG burst_spins = 0u;
    ULONG stall_spins = 0u;
    while (!InterlockedCompareExchange(&gIpa.Stopping, 0, 0)) {
        ULONG work = 0u;
        if (gIpa.Started && gIpa.Gsi) {
            if (gIpa.Reg) {
                ULONG irq_stts = IpaRd32(gIpa.Reg, IPA_REG_IRQ_STTS);
                if (irq_stts) {
                    gIpa.LastIpaIrqStts |= irq_stts;
                    IpaWr32(gIpa.Reg, IPA_REG_IRQ_CLR, irq_stts);
                }
            }
            (VOID)IpaPollChannelRx(&gIpa.ChLanRx, gIpa.LanRxPoolVirt, gIpa.LanRxPoolPhys, gIpa.LanRxBufForTre, FALSE);
            if (gIpa.DataEnabled) {
                work += IpaPollModemTxCompletions();
                work += IpaPollChannelRx(&gIpa.ChModemRx, gIpa.ModemRxPoolVirt, gIpa.ModemRxPoolPhys, gIpa.ModemRxBufForTre, TRUE);
            }
        }

        if (work > 0u) {
            InterlockedExchange64(&gIpa.LastActivityTime, (LONG64)KeQueryInterruptTime());
            stall_spins = 0u;
            burst_spins++;
            if ((burst_spins & 31u) == 0u) {
                LARGE_INTEGER zero = { .QuadPart = 0 };
                KeDelayExecutionThread(KernelMode, FALSE, &zero);
            }
            continue;
        }

        burst_spins = 0u;
        ULONGLONG now = KeQueryInterruptTime();
        ULONGLONG last_active = (ULONGLONG)InterlockedCompareExchange64(&gIpa.LastActivityTime, 0, 0);
        ULONGLONG idle_100ns = (last_active != 0ULL && now >= last_active) ? (now - last_active) : MAXULONGLONG;

        if (gIpa.DataEnabled && idle_100ns < 40000ULL) {
            /* Adaptive NAPI-like 4ms active window: 50us poll bypasses Windows 15.625ms timer tick */
            KeStallExecutionProcessor(50);
            stall_spins++;
            if ((stall_spins & 7u) == 0u) {
                LARGE_INTEGER zero = { .QuadPart = 0 };
                KeDelayExecutionThread(KernelMode, FALSE, &zero);
            }
            continue;
        }
        stall_spins = 0u;

        LARGE_INTEGER timeout;
        BOOLEAN display_on = DadaModemIsDisplayOn();
        if (gIpa.DataEnabled) {
            if (idle_100ns < 20000000ULL) {
                /* Active session (< 2 s since last TX/RX): 1 ms poll for low RTT */
                timeout.QuadPart = -10000LL;
            } else {
                /* Quiet data plane: 20 ms screen-on (> Perf CL5 break-even), 100 ms screen-off */
                timeout.QuadPart = display_on ? -200000LL : -1000000LL;
            }
        } else {
            timeout.QuadPart = display_on ? -500000LL : -2500000LL;
        }
        KeWaitForSingleObject(&gIpa.WakeEvent, Executive, KernelMode, FALSE, &timeout);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

VOID DadaIpaWake(VOID) {
    if (gIpa.Started && gIpa.LockInit && !InterlockedCompareExchange(&gIpa.Stopping, 0, 0)) {
        KeSetEvent(&gIpa.WakeEvent, IO_NO_INCREMENT, FALSE);
    }
}

VOID DadaIpaSetDevice(WDFDEVICE device) {
    gIpa.Device = device;
}

VOID DadaIpaGetStatus(DADA_MODEM_IPA_STATUS *out) {
    RtlZeroMemory(out, sizeof(*out));
    out->Size = sizeof(*out);
    out->Started = gIpa.Started ? 1u : 0u;
    out->DataEnabled = gIpa.DataEnabled ? 1u : 0u;
    out->Step = gIpa.LastStep;
    out->NtStatus = (dm_i32)gIpa.LastStatus;
    out->ScmRet = (dm_i32)gIpa.LastScmRet;
    out->SmmuReady = gIpa.SmmuReady;
    out->SmmuReason = gIpa.SmmuReason;
    out->SmmuS2cr = gIpa.SmmuS2cr;
    out->Ip0Vote = gIpa.Ip0Vote;
    out->MemOffset = gIpa.MemOffset;
    out->MemSize = gIpa.MemSize;
    out->Smem497Phys = gIpa.Smem497Phys;
    out->TxPackets = gIpa.TxPackets;
    out->TxCompleted = gIpa.TxCompleted;
    out->RxPackets = gIpa.RxPackets;
    out->RxDropped = gIpa.RxDropped;
    out->RxQueued = gIpa.RxCount;
    out->LanRxPackets = gIpa.LanRxPackets;

    if (gIpa.Reg) {
        out->HwFlavor0 = IpaRd32(gIpa.Reg, IPA_REG_FLAVOR_0);
        out->IpaIrqStts = gIpa.LastIpaIrqStts | IpaRd32(gIpa.Reg, IPA_REG_IRQ_STTS);
    }
    if (gIpa.Sram) {
        ULONG uc_base = gIpa.MemOffset + 0x1000u;
        if (uc_base + 0x28u <= DADA_IPA_MEM_SIZE) {
            out->UcRespWord  = IpaRd32(gIpa.Sram, uc_base + 0x0Cu);
            out->UcEventWord = IpaRd32(gIpa.Sram, uc_base + 0x14u);
            out->UcStateWord = IpaRd32(gIpa.Sram, uc_base + 0x20u);
            out->UcVerWord   = IpaRd32(gIpa.Sram, uc_base + 0x24u);
        }
    }
    if (gIpa.Gsi) {
        out->GsiStatus = IpaRd32(gIpa.Gsi, GSI_REG_STATUS);
        out->HwParam2 = IpaRd32(gIpa.Gsi, GSI_REG_HW_PARAM_2);
        out->HwParam4 = IpaRd32(gIpa.Gsi, GSI_REG_HW_PARAM_4);
        out->ChStateCmdTx = GsiChState(IPA_CH_AP_CMD_TX);
        out->ChStateLanRx = GsiChState(IPA_CH_AP_LAN_RX);
        out->ChStateModemTx = GsiChState(IPA_CH_AP_MODEM_TX);
        out->ChStateModemRx = GsiChState(IPA_CH_AP_MODEM_RX);
        out->GsiErrorLog = IpaRd32(gIpa.Gsi, GSI_REG_ERROR_LOG);
    }
}

NTSTATUS DadaIpaStart(DADA_MODEM_IPA_STATUS *status_out) {
    IpaEnsureLocks();
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        gIpa.LastStep = 1u;
        gIpa.LastStatus = STATUS_INVALID_LEVEL;
        DadaIpaGetStatus(status_out);
        return STATUS_INVALID_LEVEL;
    }
    if (gIpa.Started) {
        DadaIpaGetStatus(status_out);
        return STATUS_SUCCESS;
    }
    if (InterlockedCompareExchange(&gIpa.Busy, 1, 0) != 0) {
        DadaIpaGetStatus(status_out);
        return STATUS_DEVICE_BUSY;
    }

    NTSTATUS st = STATUS_SUCCESS;

    /* Step 1: Ensure SMEM transport is started so we can allocate SMEM item 497 */
    gIpa.LastStep = 1u;
    st = DadaModemTransportStart();
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 2: Program Apps SMMU bypass for IPA SIDs {0x4A0, 0x4A2} via \Device\DadaSmmu */
    gIpa.LastStep = 2u;
    st = EnsureIpaSmmuMapped();
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 3: Allocate SMEM_IPA_FILTER_TABLE (497, 0xD800 bytes) in APSS<->MPSS partition */
    gIpa.LastStep = 3u;
    st = DadaModemSmemAllocItem(DADA_IPA_SMEM_ITEM, DADA_IPA_SMEM_SIZE, &gIpa.Smem497Phys);
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 4: Vote RPMh IPA core clock (IP0 120MHz) + NOC BCMs + AOSS QMP ipa_pc=0 */
    gIpa.LastStep = 4u;
    st = DadaPasVoteIpaPower(TRUE, &gIpa.Ip0Vote);
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 5: Map IPA registers, IPA SRAM, and GSI registers */
    gIpa.LastStep = 5u;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)DADA_IPA_REG_PHYS;
    gIpa.Reg = (PUCHAR)MmMapIoSpaceEx(pa, DADA_IPA_REG_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)DADA_IPA_MEM_PHYS;
    gIpa.Sram = (PUCHAR)MmMapIoSpaceEx(pa, DADA_IPA_MEM_SIZE, PAGE_READWRITE | PAGE_WRITECOMBINE);
    pa.QuadPart = (LONGLONG)DADA_IPA_GSI_PHYS;
    gIpa.Gsi = (PUCHAR)MmMapIoSpaceEx(pa, DADA_IPA_GSI_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!gIpa.Reg || !gIpa.Sram || !gIpa.Gsi) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    /* Step 6: Configure IPA v5.5 global hardware, SRAM canaries, resources, caches BEFORE GSI fw load
     * (matches Linux ipa_probe order: ipa_config -> ipa_firmware_load -> ipa_setup). */
    gIpa.LastStep = 6u;
    IpaConfigureHardware();
    IpaWr32(gIpa.Reg, IPA_REG_IRQ_EN, 0u);
    IpaWr32(gIpa.Reg, IPA_REG_IRQ_CLR, 0xFFFFFFFFu);

    /* Step 7: Load & authenticate GSI firmware ipa_fws.mdt (PAS 0x0F -> 0x9B090000).
     * Mirrors stock ipam.ko ipa3_load_ipa_fw: if GSI_STATUS.ENABLED is already 1
     * (e.g. already authenticated by Android before AuxiliaryOS kexec), skip PAS. */
    gIpa.LastStep = 7u;
    if ((IpaRd32(gIpa.Gsi, GSI_REG_STATUS) & 1u) == 0u) {
        DADA_MODEM_BOOT_REPLY pas_rep;
        st = DadaPasBootIpaFws(&pas_rep);
        gIpa.LastScmRet = pas_rep.ScmRet;
        if (!NT_SUCCESS(st)) goto fail;
    }

    /* Step 8: Allocate DMA scratch buffers (zero, table, cmd payload, RX/TX pools, RX queue) */
    gIpa.LastStep = 8u;
    gIpa.ZeroVirt       = IpaAllocDma(PAGE_SIZE, &gIpa.ZeroPhys);
    gIpa.TableVirt      = IpaAllocDma(PAGE_SIZE, &gIpa.TablePhys);
    gIpa.CmdPayloadVirt = IpaAllocDma(PAGE_SIZE, &gIpa.CmdPayloadPhys);
    gIpa.LanRxPoolVirt  = IpaAllocDma(IPA_LAN_RX_BUFS * IPA_RX_BUF_SIZE, &gIpa.LanRxPoolPhys);
    gIpa.ModemRxPoolVirt = IpaAllocDma(IPA_MODEM_RX_BUFS * IPA_RX_BUF_SIZE, &gIpa.ModemRxPoolPhys);
    gIpa.ModemTxPoolVirt = IpaAllocDma(IPA_MODEM_TX_BUFS * IPA_TX_BUF_SIZE, &gIpa.ModemTxPoolPhys);
    gIpa.RxQueue = (IPA_RX_QSLOT *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(IPA_RX_QSLOT) * IPA_RX_QUEUE_SLOTS, 'IpaD');
    if (!gIpa.ZeroVirt || !gIpa.TableVirt || !gIpa.CmdPayloadVirt ||
        !gIpa.LanRxPoolVirt || !gIpa.ModemRxPoolVirt || !gIpa.ModemTxPoolVirt || !gIpa.RxQueue) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    /* Step 9: Wait for GSI_STATUS.ENABLED == 1, mask IRQs (polled mode), clear error log */
    gIpa.LastStep = 9u;
    BOOLEAN gsi_en = FALSE;
    for (ULONG w = 0; w < 250u; w++) {
        if ((IpaRd32(gIpa.Gsi, GSI_REG_STATUS) & 1u) != 0u) {
            gsi_en = TRUE;
            break;
        }
        IpaSleepMs(2);
    }
    if (!gsi_en) {
        st = STATUS_IO_TIMEOUT;
        goto fail;
    }
    IpaWr32(gIpa.Gsi, GSI_REG_INTSET, 1u);
    IpaWr32(gIpa.Gsi, GSI_REG_TYPE_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_SRC_CH_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_SRC_EV_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_SRC_IEOB_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_INTER_EE_CH_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_INTER_EE_EV_IRQ_MSK, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_GLOB_IRQ_EN, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_GSI_IRQ_EN, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_ERROR_LOG, 0u);
    IpaWr32(gIpa.Gsi, GSI_REG_ERROR_LOG_CLR, 0xFFFFFFFFu);

    /* Step 10: Allocate & program all 4 AP GSI channels + event rings */
    gIpa.LastStep = 10u;
    st = GsiSetupChannel(&gIpa.ChCmdTx, IPA_CH_AP_CMD_TX, IPA_EV_AP_CMD_TX, IPA_EP_AP_CMD_TX, 20u, TRUE, TRUE);
    if (!NT_SUCCESS(st)) goto fail;
    st = GsiSetupChannel(&gIpa.ChLanRx, IPA_CH_AP_LAN_RX, IPA_EV_AP_LAN_RX, IPA_EP_AP_LAN_RX, 9u, FALSE, FALSE);
    if (!NT_SUCCESS(st)) goto fail;
    st = GsiSetupChannel(&gIpa.ChModemTx, IPA_CH_AP_MODEM_TX, IPA_EV_AP_MODEM_TX, IPA_EP_AP_MODEM_TX, 25u, TRUE, FALSE);
    if (!NT_SUCCESS(st)) goto fail;
    st = GsiSetupChannel(&gIpa.ChModemRx, IPA_CH_AP_MODEM_RX, IPA_EV_AP_MODEM_RX, IPA_EP_AP_MODEM_RX, 9u, FALSE, FALSE);
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 11: Program all 4 AP IPA endpoints */
    gIpa.LastStep = 11u;
    IpaProgramEndpoints();

    /* Step 12: Start AP_COMMAND_TX and run SRAM + filter/route zero-table immediate commands */
    gIpa.LastStep = 12u;
    st = GsiChCmdWait(IPA_CH_AP_CMD_TX, GSI_OP_START, GSI_STATE_STARTED);
    if (!NT_SUCCESS(st)) goto fail;

    gIpa.LastStep = 13u;
    st = IpaMemAndTablesSetup();
    if (!NT_SUCCESS(st)) goto fail;

    /* Step 14: Start AP_LAN_RX, replenish 16 buffers, and set default route -> ep 17 */
    gIpa.LastStep = 14u;
    st = GsiChCmdWait(IPA_CH_AP_LAN_RX, GSI_OP_START, GSI_STATE_STARTED);
    if (!NT_SUCCESS(st)) goto fail;
    for (ULONG i = 0; i < IPA_LAN_RX_BUFS; i++) {
        IpaSubmitRxBuf(&gIpa.ChLanRx, gIpa.LanRxPoolPhys, gIpa.LanRxBufForTre, i);
    }
    GsiChDoorbell(&gIpa.ChLanRx);

    /* ROUTE: DEF_PIPE=17 | FRAG_DEF_PIPE=17(<<8) | DEF_HDR_TABLE(bit26) | DEF_RETAIN_HDR(bit27) */
    IpaWr32(gIpa.Reg, IPA_REG_ROUTE,
            IPA_EP_AP_LAN_RX | (IPA_EP_AP_LAN_RX << 8) | (1u << 26) | (1u << 27));

    /* Step 15: Start background polling thread */
    gIpa.LastStep = 15u;
    InterlockedExchange(&gIpa.Stopping, 0);
    InterlockedExchange64(&gIpa.LastActivityTime, 0);
    HANDLE th = NULL;
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, IpaPollThreadFn, NULL);
    if (!NT_SUCCESS(st)) goto fail;
    ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&gIpa.PollThread, NULL);
    ZwClose(th);

    gIpa.Started = TRUE;
    gIpa.LastStep = 100u;
    gIpa.LastStatus = STATUS_SUCCESS;
    InterlockedExchange(&gIpa.Busy, 0);
    DadaIpaGetStatus(status_out);
    return STATUS_SUCCESS;

fail:
    gIpa.LastStatus = st;
    InterlockedExchange(&gIpa.Busy, 0);
    DadaIpaGetStatus(status_out);
    return st;
}

NTSTATUS DadaIpaEnableData(DADA_MODEM_IPA_STATUS *status_out) {
    IpaEnsureLocks();
    if (!gIpa.Started) {
        gIpa.LastStatus = STATUS_DEVICE_NOT_READY;
        DadaIpaGetStatus(status_out);
        return STATUS_DEVICE_NOT_READY;
    }
    if (gIpa.DataEnabled) {
        DadaIpaGetStatus(status_out);
        return STATUS_SUCCESS;
    }

    gIpa.LastStep = 20u;
    NTSTATUS st = GsiChCmdWait(IPA_CH_AP_MODEM_TX, GSI_OP_START, GSI_STATE_STARTED);
    if (!NT_SUCCESS(st)) {
        gIpa.LastStatus = st;
        DadaIpaGetStatus(status_out);
        return st;
    }
    gIpa.LastStep = 21u;
    st = GsiChCmdWait(IPA_CH_AP_MODEM_RX, GSI_OP_START, GSI_STATE_STARTED);
    if (!NT_SUCCESS(st)) {
        gIpa.LastStatus = st;
        DadaIpaGetStatus(status_out);
        return st;
    }

    for (ULONG i = 0; i < IPA_MODEM_RX_BUFS; i++) {
        IpaSubmitRxBuf(&gIpa.ChModemRx, gIpa.ModemRxPoolPhys, gIpa.ModemRxBufForTre, i);
    }
    GsiChDoorbell(&gIpa.ChModemRx);

    gIpa.DataEnabled = TRUE;
    gIpa.LastStep = 200u;
    gIpa.LastStatus = STATUS_SUCCESS;
    InterlockedExchange64(&gIpa.LastActivityTime, (LONG64)KeQueryInterruptTime());
    KeSetEvent(&gIpa.WakeEvent, IO_NO_INCREMENT, FALSE);
    DadaIpaGetStatus(status_out);
    return STATUS_SUCCESS;
}

NTSTATUS DadaIpaTx(const UCHAR *data, ULONG len) {
    if (!gIpa.Started || !gIpa.DataEnabled || !gIpa.ModemTxPoolVirt) return STATUS_DEVICE_NOT_READY;
    if (!data || len == 0u || len > IPA_TX_BUF_SIZE) return STATUS_INVALID_PARAMETER;

    /* Reclaim any completed TX descriptors first */
    IpaPollModemTxCompletions();

    KIRQL irql;
    KeAcquireSpinLock(&gIpa.TxLock, &irql);
    if (gIpa.ModemTxInFlight >= IPA_MODEM_TX_BUFS) {
        KeReleaseSpinLock(&gIpa.TxLock, irql);
        return STATUS_DEVICE_BUSY;
    }
    ULONG buf_idx = gIpa.ModemTxNextBuf % IPA_MODEM_TX_BUFS;
    gIpa.ModemTxNextBuf++;
    gIpa.ModemTxInFlight++;

    PUCHAR dst = gIpa.ModemTxPoolVirt + (SIZE_T)buf_idx * IPA_TX_BUF_SIZE;
    RtlCopyMemory(dst, data, len);
    KeMemoryBarrier();

    IPA_GSI_CHAN *c = &gIpa.ChModemTx;
    GSI_TRE *t = &c->TreVirt[c->TreIdx % IPA_RING_COUNT];
    t->Addr = gIpa.ModemTxPoolPhys + (ULONGLONG)buf_idx * IPA_TX_BUF_SIZE;
    t->LenOpcode = (USHORT)len;
    t->Reserved = 0u;
    t->Flags = TRE_FLAG_TYPE(GSI_RE_XFER) | TRE_FLAG_IEOT;
    c->TreIdx++;
    gIpa.TxPackets++;
    GsiChDoorbell(c);
    KeReleaseSpinLock(&gIpa.TxLock, irql);

    InterlockedExchange64(&gIpa.LastActivityTime, (LONG64)KeQueryInterruptTime());
    KeSetEvent(&gIpa.WakeEvent, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS DadaIpaRx(ULONG timeout_ms, DADA_MODEM_IPA_RX_REP *rep) {
    if (!gIpa.LockInit || InterlockedCompareExchange(&gIpa.Stopping, 0, 0) != 0 ||
        !gIpa.Started || !gIpa.DataEnabled) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (timeout_ms > 5000u) timeout_ms = 5000u;

    for (ULONG pass = 0; pass < 2u; pass++) {
        if (InterlockedCompareExchange(&gIpa.Stopping, 0, 0) != 0) return STATUS_DEVICE_NOT_READY;
        KIRQL irql;
        KeAcquireSpinLock(&gIpa.RxLock, &irql);
        if (!gIpa.Started || !gIpa.DataEnabled || !gIpa.RxQueue) {
            KeReleaseSpinLock(&gIpa.RxLock, irql);
            return STATUS_DEVICE_NOT_READY;
        }
        if (gIpa.RxCount > 0u) {
            IPA_RX_QSLOT *s = &gIpa.RxQueue[gIpa.RxTail];
            rep->Bytes = s->Length;
            RtlCopyMemory(rep->Data, s->Data, s->Length);
            gIpa.RxTail = (gIpa.RxTail + 1u) % IPA_RX_QUEUE_SLOTS;
            gIpa.RxCount--;
            rep->Remaining = gIpa.RxCount;
            rep->RxPackets = gIpa.RxPackets;
            rep->RxDropped = gIpa.RxDropped;
            KeReleaseSpinLock(&gIpa.RxLock, irql);
            return STATUS_SUCCESS;
        }
        KeReleaseSpinLock(&gIpa.RxLock, irql);
        if (pass == 0u && timeout_ms > 0u) {
            LARGE_INTEGER to;
            to.QuadPart = -(LONGLONG)timeout_ms * 10000LL;
            NTSTATUS wst = KeWaitForSingleObject(&gIpa.RxEvent, Executive, KernelMode, FALSE, &to);
            if (InterlockedCompareExchange(&gIpa.Stopping, 0, 0) != 0) return STATUS_DEVICE_NOT_READY;
            if (wst == STATUS_TIMEOUT) return STATUS_IO_TIMEOUT;
        }
    }
    return STATUS_IO_TIMEOUT;
}

VOID DadaIpaStop(VOID) {
    if (!gIpa.Started && !gIpa.PollThread && !gIpa.Reg && !gIpa.Sram && !gIpa.Gsi && !gIpa.RxQueue) {
        return;
    }
    InterlockedExchange(&gIpa.Stopping, 1);
    if (gIpa.LockInit) {
        KeSetEvent(&gIpa.WakeEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&gIpa.RxEvent, IO_NO_INCREMENT, FALSE);
    }
    if (gIpa.PollThread) {
        KeWaitForSingleObject(gIpa.PollThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(gIpa.PollThread);
        gIpa.PollThread = NULL;
    }
    gIpa.DataEnabled = FALSE;
    gIpa.Started = FALSE;

    if (gIpa.Gsi) {
        if (GsiChState(IPA_CH_AP_MODEM_RX) == GSI_STATE_STARTED) (VOID)GsiChCmdWait(IPA_CH_AP_MODEM_RX, GSI_OP_STOP, GSI_STATE_STOPPED);
        if (GsiChState(IPA_CH_AP_MODEM_TX) == GSI_STATE_STARTED) (VOID)GsiChCmdWait(IPA_CH_AP_MODEM_TX, GSI_OP_STOP, GSI_STATE_STOPPED);
        if (GsiChState(IPA_CH_AP_LAN_RX) == GSI_STATE_STARTED)   (VOID)GsiChCmdWait(IPA_CH_AP_LAN_RX, GSI_OP_STOP, GSI_STATE_STOPPED);
        if (GsiChState(IPA_CH_AP_CMD_TX) == GSI_STATE_STARTED)   (VOID)GsiChCmdWait(IPA_CH_AP_CMD_TX, GSI_OP_STOP, GSI_STATE_STOPPED);
        MmUnmapIoSpace(gIpa.Gsi, DADA_IPA_GSI_SIZE);
        gIpa.Gsi = NULL;
    }
    if (gIpa.Sram) { MmUnmapIoSpace(gIpa.Sram, DADA_IPA_MEM_SIZE); gIpa.Sram = NULL; }
    if (gIpa.Reg)  { MmUnmapIoSpace(gIpa.Reg, DADA_IPA_REG_SIZE); gIpa.Reg = NULL; }

    IpaFreeDma((PUCHAR *)&gIpa.ChCmdTx.TreVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChCmdTx.EvVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChLanRx.TreVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChLanRx.EvVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChModemTx.TreVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChModemTx.EvVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChModemRx.TreVirt, IPA_RING_BYTES);
    IpaFreeDma((PUCHAR *)&gIpa.ChModemRx.EvVirt, IPA_RING_BYTES);
    IpaFreeDma(&gIpa.ZeroVirt, PAGE_SIZE);
    IpaFreeDma(&gIpa.TableVirt, PAGE_SIZE);
    IpaFreeDma(&gIpa.CmdPayloadVirt, PAGE_SIZE);
    IpaFreeDma(&gIpa.LanRxPoolVirt, IPA_LAN_RX_BUFS * IPA_RX_BUF_SIZE);
    IpaFreeDma(&gIpa.ModemRxPoolVirt, IPA_MODEM_RX_BUFS * IPA_RX_BUF_SIZE);
    IpaFreeDma(&gIpa.ModemTxPoolVirt, IPA_MODEM_TX_BUFS * IPA_TX_BUF_SIZE);
    {
        IPA_RX_QSLOT *rxq = NULL;
        if (gIpa.LockInit) {
            KIRQL irql;
            KeAcquireSpinLock(&gIpa.RxLock, &irql);
            rxq = gIpa.RxQueue;
            gIpa.RxQueue = NULL;
            gIpa.RxHead = gIpa.RxTail = gIpa.RxCount = 0u;
            KeReleaseSpinLock(&gIpa.RxLock, irql);
        } else {
            rxq = gIpa.RxQueue;
            gIpa.RxQueue = NULL;
        }
        if (rxq) ExFreePoolWithTag(rxq, 'IpaD');
    }
}

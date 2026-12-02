#pragma once
#include "ibs.h"
#include <ntifs.h>
#include <wdf.h>
#include <bthxddi.h>
#ifndef BOOL
typedef int BOOL;
#endif
#ifndef DWORD
typedef unsigned long DWORD;
#endif
#include <bthhfpddi.h>
#include "sco.h"
#define QBT_TAG 'tBaD'
#define QBT_PACKET_MAX 4096u
#define QBT_RING_SIZE 65536u
#define QBT_RX_LIMIT 128u
#define QBT_FW_ROOT L"\\SystemRoot\\System32\\drivers\\dada-bt\\"
typedef struct _QBT_PACKET {
    LIST_ENTRY Link;
    ULONG Length;
    UCHAR Data[1];
} QBT_PACKET;
typedef struct {
    PUCHAR Bytes;
    ULONG Length;
    ULONG OrigLength;
} QBT_REQUEST;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(QBT_REQUEST, QbtRequest)
typedef struct _QBT {
    WDFDEVICE Device;
    BOOLEAN Enabled;
    ULONG TraceCount, Trace[96];
    WDFINTERRUPT Interrupt;
    WDFDPC Dpc;
    WDFTIMER Timer;
    WDFSPINLOCK WorkLock;
    WDFQUEUE Writes, Reads[2];
    PUCHAR U, G, Pins, Core, Cfg, Obs, Ch;
    ULONG AddedVotes, OldRoot[4], OldDfs, OldPins[4], OldUart[30];
    BOOLEAN Voted, RootSaved, UartSaved, PinsSaved, ResetReleased, ResetSaved;
    UCHAR OldReset;
    ULONGLONG BootDeadline;
    volatile LONG Online, Fault;
    ULONG FaultWhere, FaultM, FaultS, FaultInfo;
    BOOLEAN Paused, AckPending, TxDone;
    PUCHAR TxBytes;
    ULONG TxLength, TxAt;
    WDFREQUEST TxRequest, PendingWrite;
    QBT_IBS Ibs;
    UCHAR AckByte;
    ULONGLONG TxDeadline;
    UCHAR Ring[QBT_RING_SIZE];
    ULONG RingRead, RingWrite;
    UCHAR Frame[QBT_PACKET_MAX + 1];
    ULONG FrameHave, PacketCount;
    LIST_ENTRY Packets[2];
    /* SCO over H4 UART (type == 0x03) broker state */
    WDFSPINLOCK ScoLock;
    ULONG ScoConfigFlags;
    BOOLEAN ScoActive;
    USHORT ScoHandle;
    UCHAR ScoLinkType;
    UCHAR ScoAirMode;
    USHORT ScoRxPacketLen;
    USHORT ScoTxPacketLen;
    ULONG HcScoPktLen;
    ULONG HcScoMaxPkts;
    BOOLEAN Upgraded0428Pending;
    ULONG ScoRxPackets, ScoRxGoodPackets, ScoRxBadPackets, ScoRxBytes, ScoRxDroppedBytes;
    ULONG ScoTxPackets, ScoTxBytes, ScoTxDroppedPackets, ScoTxCompleted;
    ULONG LastScoCmdOpcode, LastScoCmdLen, PatchedScoCmdCount;
    UCHAR LastScoCmdBytes[64];
    ULONG ScoCompleteEvents, ScoDisconnectEvents;
    UCHAR LastScoEvent[20];
    UCHAR ScoRxRing[DADA_BT_SCO_RING_SIZE];
    ULONG ScoRxRead, ScoRxWrite;
    UCHAR ScoTxRing[DADA_BT_SCO_RING_SIZE];
    ULONG ScoTxRingRead, ScoTxRingWrite, ScoTxRingCount;
    UCHAR ScoTxSlots[DADA_BT_SCO_TX_SLOTS][4u + DADA_BT_SCO_MAX_PAYLOAD];
    USHORT ScoTxSlotLen[DADA_BT_SCO_TX_SLOTS];
    ULONG ScoTxRead, ScoTxWrite, ScoTxCount;
    UCHAR ScoTxWire[4u + DADA_BT_SCO_MAX_PAYLOAD];
} QBT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(QBT, QbtDevice)
static __forceinline ULONG QbtRead(PUCHAR p, ULONG o) {
    return READ_REGISTER_ULONG((PULONG)(p + o));
}
static __forceinline VOID QbtWrite(PUCHAR p, ULONG o, ULONG v) {
    WRITE_REGISTER_ULONG((PULONG)(p + o), v);
    KeMemoryBarrier();
}
NTSTATUS QbtMap(QBT *, WDFCMRESLIST);
VOID QbtUnmap(QBT *);
NTSTATUS QbtStart(QBT *);
VOID QbtStop(QBT *);
NTSTATUS QbtSend(QBT *, const UCHAR *, ULONG);
ULONG QbtReceive(QBT *, UCHAR *, ULONG);
NTSTATUS QbtFastClock(QBT *);
NTSTATUS QbtHardwareStart(QBT *);
VOID QbtIrqOff(QBT *);
VOID QbtRuntimeFill(QBT *);
VOID QbtDrainRx(QBT *);
EVT_WDF_INTERRUPT_ISR QbtIsr;
EVT_WDF_INTERRUPT_ENABLE QbtInterruptEnable;
EVT_WDF_INTERRUPT_DISABLE QbtInterruptDisable;

VOID QbtRecord(QBT *, ULONG, NTSTATUS);
NTSTATUS QbtProbe(QBT *);
static __forceinline VOID QbtSetFault(QBT *c, NTSTATUS st, ULONG where, ULONG m, ULONG s, ULONG info) {
    if (InterlockedCompareExchange(&c->Fault, st, 0) == 0) {
        c->FaultWhere = where;
        c->FaultM = m;
        c->FaultS = s;
        c->FaultInfo = info;
    }
}

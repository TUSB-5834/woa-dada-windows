/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Internal kernel header for Xiaomi 15 (dada, SM8750-AB) KMDF 1.33 fingerprint
 * driver (dada_fp.sys, ROOT\DADAFP).
 */
#ifndef DADA_FP_H
#define DADA_FP_H

#include <ntddk.h>
#include <wdf.h>

/* winbio_ioctl.h uses Win32 types that are not declared by ntddk.h. */
typedef ULONG DWORD;
typedef UCHAR BYTE;
typedef LONG HRESULT;
typedef LONG BOOL;
typedef struct { LONG x, y; } POINT;
typedef struct { LONG left, top, right, bottom; } RECT;
#ifndef SECURITY_MAX_SID_SIZE
#define SECURITY_MAX_SID_SIZE 68
#endif
#include <winbio_ioctl.h>
#include <winbio_err.h>

#include "dada_fp_abi.h"
#include "fp_proto.h"
#include "fp_wbdi_codec.h"
#include "fp_state.h"

#ifndef WINBIO_S_OK
#define WINBIO_S_OK                 ((HRESULT)0x00000000L)
#endif
#ifndef E_NOTIMPL
#define E_NOTIMPL                   ((HRESULT)0x80004001L)
#endif

#define DADA_FP_POOL_TAG            'pFaD'
#define DADA_FP_MAX_CAPTURE_BYTES   (384u * 1024u)

typedef struct {
    PUCHAR  Rsc;
    PUCHAR  CmdDb;
    PUCHAR  Pin76;
    PUCHAR  Pin85;
    PUCHAR  Pin111;
    ULONG   RpmhMajor;
    ULONG   SBase;
    ULONG   HBase;
    BOOLEAN RpmhInit;
    BOOLEAN RpmhFaulted;
    BOOLEAN Mapped;
    BOOLEAN PinsSaved;
    BOOLEAN PoweredOn;
    ULONG   SavedCtl76;
    ULONG   SavedIo76;
    ULONG   SavedCtl85;
    ULONG   SavedIo85;
    ULONG   SavedCtl111;
    ULONG   SavedIo111;
} DADA_FP_HW_CTX;

typedef struct {
    WDFDEVICE                   Device;
    WDFDEVICE                   ControlDevice;
    WDFQUEUE                    CaptureQueue;
    WDFWAITLOCK                 StateLock;
    KEVENT                      WorkerWake;
    PKTHREAD                    WorkerThread;
    volatile LONG               Stopping;
    DADA_FP_HW_CTX              Hw;
    FP_STATE_MACHINE            Sm;
    ULONG                       ChipId;
    BOOLEAN                     ChipIdValid;
    UCHAR                       Uid[32];
    BOOLEAN                     UidValid;
    UINT64                      ActiveCaptureId;
    FP_WBDI_CAPTURE_PARAMETERS  ActiveCaptureParams;
    BOOLEAN                     HaveActiveParams;
    DADA_FP_OVERLAY_STATE       Overlay;
} DADA_FP_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_FP_CONTEXT, DadaFpContext);

typedef struct {
    WDFDEVICE Parent;
} DADA_FP_CTRL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_FP_CTRL_CONTEXT, DadaFpCtrlContext);

/* hw.c: RPMh ldob9 + 3x 0x1000 TLMM pin pages (76, 85, 111) */
NTSTATUS FpHwMap(DADA_FP_HW_CTX *Hw);
VOID     FpHwUnmap(DADA_FP_HW_CTX *Hw);
NTSTATUS FpRpmhVoteLdo(DADA_FP_HW_CTX *Hw, const CHAR *ResourceName, ULONG MilliVolts, BOOLEAN Enable);
NTSTATUS FpHwPowerOn(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut);
NTSTATUS FpHwPowerOff(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut);
NTSTATUS FpHwPowerCycle(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut);
NTSTATUS FpHwResetPulse(DADA_FP_HW_CTX *Hw);
NTSTATUS FpHwSetIntr2(DADA_FP_HW_CTX *Hw, BOOLEAN High);
VOID     FpHwReadPins(const DADA_FP_HW_CTX *Hw, ULONG *Gpio76Out, ULONG *Gpio111Out, ULONG *Gpio85In, ULONG *Gpio85IntrStatus);

/* qtee_fp.c: EL1 SCM + SHM_BRIDGE + IMemRegion + CAppLoader + QSEECom_send_cmd + CBO trace */
NTSTATUS DadaFpQteeInit(DADA_FP_QTEE_INFO *InfoOut);
NTSTATUS DadaFpQteeLoadTa(const CHAR *Name, const UCHAR *ElfData, ULONG ElfSize, DADA_FP_LOAD_TA_REP *RepOut);
NTSTATUS DadaFpQteeSendCmd(const UCHAR *ReqBuf, ULONG ReqLen, UCHAR *RspBuf, ULONG RspLen, LONG *ScmRetOut, LONG *QteeResOut);
NTSTATUS DadaFpQteeAuxLoadTa(const CHAR *Name, const UCHAR *ElfData, ULONG ElfSize, DADA_FP_LOAD_TA_REP *RepOut);
NTSTATUS DadaFpQteeAuxSendCmd(const UCHAR *ReqBuf, ULONG ReqLen, UCHAR *RspBuf, ULONG RspLen, LONG *ScmRetOut, LONG *QteeResOut);
VOID     DadaFpQteeAuxCloseTa(VOID);
NTSTATUS DadaFpQteeKmSendCmd(const UCHAR *ReqBuf, ULONG ReqLen, UCHAR *RspBuf, ULONG RspLen, ULONG *ActualRspLenOut, LONG *ScmRetOut, LONG *QteeResOut);
NTSTATUS DadaFpQteeFreeMemObj(ULONG MemObjId);
NTSTATUS DadaFpQteeListenerCreate(const DADA_FP_LISTENER_REQ *Req, DADA_FP_LISTENER_REP *Rep);
NTSTATUS DadaFpQteeCbWait(ULONG TimeoutMs, DADA_FP_CB_EVENT *EvOut);
NTSTATUS DadaFpQteeCbReply(const DADA_FP_CB_REPLY *Rep);
NTSTATUS DadaFpQteeShmRead(ULONG Slot, ULONG Offset, UCHAR *Dst, ULONG Len);
NTSTATUS DadaFpQteeShmWrite(ULONG Slot, ULONG Offset, const UCHAR *Src, ULONG Len);
VOID     DadaFpQteeFillSnapshot(DADA_FP_SNAPSHOT *Snap);
VOID     DadaFpQteeCleanup(VOID);

/* wbdi.c: WBDI device interface IOCTLs + race-free cancelable capture queue */
NTSTATUS DadaFpWbdiInit(WDFDEVICE Device, DADA_FP_CONTEXT *Ctx);
VOID     DadaFpWbdiIoctl(WDFQUEUE Queue, WDFREQUEST Request, size_t OutLen, size_t InLen, ULONG Code);
VOID     DadaFpWbdiCancelOnQueue(WDFQUEUE Queue, WDFREQUEST Request);
VOID     DadaFpWbdiAbortAll(DADA_FP_CONTEXT *Ctx, HRESULT WinBioHr, NTSTATUS NtSt);
VOID     DadaFpWbdiWorkerTick(DADA_FP_CONTEXT *Ctx);

/* driver.c: Diagnostic control device IOCTL handler */
VOID     DadaFpDiagIoctl(WDFQUEUE Queue, WDFREQUEST Request, size_t OutLen, size_t InLen, ULONG Code);

#endif /* DADA_FP_H */

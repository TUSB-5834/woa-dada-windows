/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Multi-client overlapped Named Pipe IPC server (\\.\pipe\DadaPhone) for
 * dada_modem_service.exe. Freestanding Win32 (no CRT).
 */
#ifndef DADA_MODEM_PHONE_IPC_H
#define DADA_MODEM_PHONE_IPC_H

#include <windows.h>
#include "phone_ipc_proto.h"

#define DADA_PHONE_IPC_PIPE_NAME_W      L"\\\\.\\pipe\\DadaPhone"
#define DADA_PHONE_IPC_MAX_CLIENTS      4u

typedef void (*DADA_PHONE_LOG_FN)(const char *line);
typedef dm_u32 (*DADA_PHONE_REQ_FN)(void *ctx, const DADA_PHONE_REQ *req, char *resp_out, dm_u32 resp_cap);

typedef struct DADA_PHONE_IPC DADA_PHONE_IPC;

typedef struct {
    DADA_PHONE_IPC *Owner;
    HANDLE Pipe;
    HANDLE Thread;
    HANDLE ReadEv;
    HANDLE WriteEv;
    CRITICAL_SECTION WriteLock;
    volatile LONG Active;
} DADA_PHONE_CLIENT;

struct DADA_PHONE_IPC {
    HANDLE StopEvent;
    HANDLE AcceptThread;
    CRITICAL_SECTION ClientsLock;
    DADA_PHONE_CLIENT Clients[DADA_PHONE_IPC_MAX_CLIENTS];
    DADA_PHONE_REQ_FN OnReq;
    void *OnReqCtx;
    DADA_PHONE_LOG_FN LogFn;
    int Started;
};

int DadaPhoneIpcStart(DADA_PHONE_IPC *ipc, HANDLE stop_event,
                      DADA_PHONE_REQ_FN on_req, void *on_req_ctx,
                      DADA_PHONE_LOG_FN log_fn);
void DadaPhoneIpcBroadcast(DADA_PHONE_IPC *ipc, const char *data, dm_u32 len);
void DadaPhoneIpcStop(DADA_PHONE_IPC *ipc);

#endif

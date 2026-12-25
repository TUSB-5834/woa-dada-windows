/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_MODEM_QTEE_PROTO_H
#define DADA_MODEM_QTEE_PROTO_H

#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* QTEE listener service IDs & buffer sizes (Qualcomm minkipc reference) */
#define DADA_QTEE_UID_REG_LISTENER_CBO  87u
#define DADA_QTEE_UID_PFM               119u
#define DADA_QTEE_UID_QWESC_SVC102      102u
#define DADA_QTEE_UID_MODEM_124         124u

#define DADA_QTEE_LISTENER_FS           0x000Au   /* 10 */
#define DADA_QTEE_LISTENER_TIME         0x000Bu   /* 11 */
#define DADA_QTEE_LISTENER_RPMB         0x2000u   /* 8192 */
#define DADA_QTEE_LISTENER_GPFS         0x7000u   /* 28672 */

#define DADA_QTEE_SHM_SIZE_FS           20480u    /* >= 20040, page-aligned (5 pages) */
#define DADA_QTEE_SHM_SIZE_TIME         20480u    /* page-aligned (5 pages) */
#define DADA_QTEE_SHM_SIZE_RPMB         20480u    /* >= 20040, page-aligned (5 pages) */
#define DADA_QTEE_SHM_SIZE_GPFS         516096u   /* 504 * 1024, page-aligned */

/* RPMB constants */
#define DADA_RPMB_FRAME_SIZE            512u
#define DADA_RPMB_CMD_INIT              0x101u
#define DADA_RPMB_CMD_READ              0x102u
#define DADA_RPMB_CMD_WRITE             0x103u
#define DADA_RPMB_CMD_PARTITION         0x104u
#define DADA_RPMB_DEV_TYPE_UFS          9u

#define DADA_RPMB_REQ_KEY_PROVISION     0x0001u
#define DADA_RPMB_REQ_READ_WR_COUNTER   0x0002u
#define DADA_RPMB_REQ_AUTH_WRITE        0x0003u
#define DADA_RPMB_REQ_AUTH_READ         0x0004u
#define DADA_RPMB_REQ_READ_RESULT       0x0005u

typedef struct {
    dm_u32 NumSectors;     /* Total RPMB size in 512-byte sectors */
    dm_u32 RelWrCount;     /* Max frames per single RPMB transfer */
    dm_u32 DevType;        /* DADA_RPMB_DEV_TYPE_UFS (9) */
    dm_u32 AllowAuthWrite; /* 0 = strict read-only; 1 = permit TZ-signed 0x0003 AUTH_WRITE (NEVER 0x0001) */
} DADA_RPMB_INFO;

typedef struct {
    dm_u32 InitCalls;
    dm_u32 ReadCalls;
    dm_u32 ReadFrames;
    dm_u32 WriteCalls;
    dm_u32 WriteFrames;
    dm_u32 RejectedWrites;
    dm_u32 Errors;
} DADA_RPMB_STATS;

/*
 * Platform callback to execute a SINGLE RPMB transaction:
 * sends `req_frames` x 512B request frames (`req_frames_buf`) and reads
 * `resp_frames` x 512B into `resp_buf`. Returns 0 on success, non-zero on error.
 */
typedef int (*DADA_RPMB_IO_FN)(
    void *ctx,
    const dm_u8 *req_frame512,
    dm_u8 *resp_buf,
    dm_u32 resp_frames);

typedef int (*DADA_RPMB_WRITE_IO_FN)(
    void *ctx,
    const dm_u8 *req_frames_buf,
    dm_u32 req_frames,
    dm_u8 *resp_frame512);

int DadaRpmbFrameIsReadOnly(const dm_u8 *frame512);
int DadaRpmbFrameIsAuthWrite(const dm_u8 *frame512);

int DadaRpmbDispatchEx(
    dm_u8 *buf,
    dm_u32 buf_len,
    const DADA_RPMB_INFO *info,
    DADA_RPMB_IO_FN io_fn,
    DADA_RPMB_WRITE_IO_FN write_io_fn,
    void *io_ctx,
    DADA_RPMB_STATS *stats);

int DadaRpmbDispatch(
    dm_u8 *buf,
    dm_u32 buf_len,
    const DADA_RPMB_INFO *info,
    DADA_RPMB_IO_FN io_fn,
    void *io_ctx,
    DADA_RPMB_STATS *stats);

/* Pure in-memory read-only SecureFS (listener 10) & GPFS (listener 28672) */
#define DADA_MEMFS_MAX_FILES            32u
#define DADA_MEMFS_MAX_FDS              16u
#define DADA_MEMFS_MAX_DIRS             4u
#define DADA_MEMFS_NAME_MAX             128u

typedef struct {
    char Name[DADA_MEMFS_NAME_MAX];
    const dm_u8 *Data;
    dm_u32 Size;
} DADA_MEMFS_FILE;

typedef struct {
    dm_u32 Used;
    dm_u32 FileIdx;
    dm_u32 Pos;
} DADA_MEMFS_FD;

typedef struct {
    dm_u32 Used;
    dm_u32 NextIdx;
} DADA_MEMFS_DIR;

typedef struct {
    dm_u32 FileCount;
    DADA_MEMFS_FILE Files[DADA_MEMFS_MAX_FILES];
    DADA_MEMFS_FD Fds[DADA_MEMFS_MAX_FDS];
    DADA_MEMFS_DIR Dirs[DADA_MEMFS_MAX_DIRS];
    dm_i32 LastErrno;
    dm_u32 FsCalls;
    dm_u32 GpfsCalls;
    dm_u32 ReadBytes;
    dm_u32 RejectedWrites;
} DADA_MEMFS;

void DadaMemfsInit(DADA_MEMFS *fs);
int DadaMemfsAddFile(DADA_MEMFS *fs, const char *name, const dm_u8 *data, dm_u32 size);
int DadaMemfsFindFile(const DADA_MEMFS *fs, const char *raw_path);
int DadaMemfsIsDirPath(const char *raw_path);

int DadaFsDispatch(DADA_MEMFS *fs, dm_u8 *buf, dm_u32 buf_len);
int DadaGpfsDispatch(DADA_MEMFS *fs, dm_u8 *buf, dm_u32 buf_len);

/* MINK-over-QRTR (lxcom_sock.h) minimal wire helpers for service 5013 */
#define DADA_LXCOM_REQUEST              1u
#define DADA_LXCOM_SUCCESS              2u
#define DADA_LXCOM_ERROR                3u
#define DADA_LXCOM_CLOSE                4u

typedef struct {
    dm_u32 Size;
    dm_u32 Type;
    dm_u32 InvokeId;
    dm_i32 Handle;
    dm_i32 Op;
    dm_i32 Counts;
    dm_u32 NumIb;
    dm_u32 NumOb;
    dm_u32 NumIo;
    dm_u32 NumOo;
    const dm_u8 *Ib0;
    dm_u32 Ib0Len;
    dm_u32 Ob0Max;
} DADA_LXCOM_REQ;

int DadaLxcomParseReq(const dm_u8 *pkt, dm_u32 len, DADA_LXCOM_REQ *out);
dm_u32 DadaLxcomBuildErr(dm_u8 *out, dm_u32 cap, dm_u32 invoke_id, dm_i32 err);
dm_u32 DadaLxcomBuildSuccObj(dm_u8 *out, dm_u32 cap, dm_u32 invoke_id, dm_u16 obj_flags, dm_u16 obj_handle);
dm_u32 DadaLxcomBuildSuccBuf(dm_u8 *out, dm_u32 cap, dm_u32 invoke_id, const dm_u8 *buf, dm_u32 len);

/* QTEELS (QRTR service 1059) symmetric 4-TLV request/indication helpers */
#define DADA_QTEELS_MAX_PAYLOAD         1024u
#define DADA_QTEELS_MAX_IND_LEN         1052u /* 7(QMI)+7(t=1)+5(t=2)+4(t=3)+1029(t=4) = 0x41c */

typedef struct {
    dm_u16 QmiTxn;
    dm_u16 MsgId;
    dm_u32 Field0;
    dm_u16 Transaction;
    dm_u8 Secure;
    dm_u8 HasTransaction;
    dm_u8 HasSecure;
    dm_u8 BlobTag;
    const dm_u8 *Payload;
    dm_u32 PayloadLen;
} DADA_QTEELS_REQ;

int DadaQteelsParseReq(const dm_u8 *qmi_pkt, dm_u32 qmi_len, DADA_QTEELS_REQ *out);
dm_u32 DadaQteelsBuildInd(
    dm_u8 *out,
    dm_u32 cap,
    dm_u16 qmi_txn,
    dm_u16 msg_id,
    dm_u32 status,
    dm_u16 transaction,
    dm_u8 secure,
    const dm_u8 *payload,
    dm_u32 payload_len);

#ifdef __cplusplus
}
#endif

#endif

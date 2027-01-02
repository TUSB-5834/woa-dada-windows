/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WDF model for the production handlers extracted by km_queue_test.py. */
#include "../core.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef int NTSTATUS;
typedef void VOID;
typedef void *PVOID;
typedef unsigned long ULONG;
typedef unsigned long ULONG_PTR;
typedef long LONG;
typedef int WDF_POWER_DEVICE_STATE;
typedef void *HANDLE;
typedef void *PKTHREAD;
typedef struct { int flags; } OBJECT_ATTRIBUTES;
typedef struct device *WDFDEVICE;
typedef struct queue *WDFQUEUE;
typedef struct request *WDFREQUEST;
typedef struct {
    WDFDEVICE parent;
} DN_CONTROL_CONTEXT;
typedef struct {
    WDFDEVICE control_device;
    WDFQUEUE pending_reads;
    int *io_lock;
    int poll_wake;
    void *poll_thread;
    volatile LONG stopping, pending_read_count;
    DN_CORE core;
} DN_KM_CONTEXT;
struct device {
    int control, deleted;
    DN_KM_CONTEXT *km;
    DN_CONTROL_CONTEXT ctx;
    WDFQUEUE default_queue;
};
struct queue {
    WDFDEVICE device;
    WDFREQUEST requests[16];
    size_t count;
    int manual;
};
struct request {
    WDFQUEUE queue;
    int completed, queued;
    NTSTATUS status;
    size_t information;
    uint8_t output[DADA_NFC_MAX_FRAME_BYTES];
};

#define STATUS_SUCCESS 0
#define STATUS_INVALID_PARAMETER -1
#define STATUS_NO_SUCH_DEVICE -2
#define STATUS_IO_DEVICE_ERROR -3
#define STATUS_DEVICE_PROTOCOL_ERROR -4
#define STATUS_IO_TIMEOUT -5
#define STATUS_DEVICE_NOT_READY -6
#define STATUS_UNSUCCESSFUL -7
#define STATUS_CANCELLED -8
#define STATUS_INVALID_DEVICE_REQUEST -9
#define STATUS_BUFFER_TOO_SMALL -10
#define STATUS_DEVICE_BUSY -11
#define NT_SUCCESS(s) ((s) >= 0)
#define FALSE 0
#define IO_NO_INCREMENT 0
#define Executive 0
#define KernelMode 0
#define THREAD_ALL_ACCESS 1
#define OBJ_KERNEL_HANDLE 2
#define InitializeObjectAttributes(a,n,f,r,s) ((a)->flags = (f))
#define UNREFERENCED_PARAMETER(x) ((void)(x))
#define RtlCopyMemory memcpy
#define RtlZeroMemory(p,n) memset(p, 0, n)

static DN_KM_CONTEXT c;
static struct device parent, ctrl;
static struct queue incoming, pending;
static int lock, cancel_on_submit, fail_submit, stop_on_acquire, stop_after_receive;
static int fail_thread_create, fail_thread_reference, thread_waits, thread_closes;
static void *thread_type;
static void **PsThreadType = &thread_type;
static uint8_t stream[64];
static size_t stream_pos, stream_len;
static void DnReadCanceledOnQueue(WDFQUEUE q, WDFREQUEST r);
static void PurgePendingReads(DN_KM_CONTEXT *ctx);
static LONG InterlockedIncrement(volatile LONG *p) { return ++*p; }
static LONG InterlockedDecrement(volatile LONG *p) { assert(*p > 0); return --*p; }
static LONG InterlockedCompareExchange(volatile LONG *p, LONG v, LONG match) {
    LONG old = *p; if (old == match) *p = v; return old;
}
static LONG InterlockedExchange(volatile LONG *p, LONG v) { LONG old = *p; *p = v; return old; }
static WDFDEVICE WdfIoQueueGetDevice(WDFQUEUE q) { return q->device; }
static DN_KM_CONTEXT *DnKmContext(WDFDEVICE d) { assert(!d->control); return d->km; }
static DN_CONTROL_CONTEXT *DnControlContext(WDFDEVICE d) { assert(d->control); return &d->ctx; }
static void WdfWaitLockAcquire(int *p, void *timeout) {
    (void)timeout; assert(!*p); *p = 1;
    if (stop_on_acquire) { stop_on_acquire = 0; c.stopping = 1; }
}
static void WdfWaitLockRelease(int *p) {
    assert(*p); *p = 0;
    if (stop_after_receive && stream_pos != 0) {
        stop_after_receive = 0;
        *p = 1; dn_close(&c.core); PurgePendingReads(&c); *p = 0;
    }
}
static void WdfRequestComplete(WDFREQUEST r, NTSTATUS status) {
    assert(!r->completed && !r->queued); r->completed = 1; r->status = status;
}
static void WdfRequestCompleteWithInformation(WDFREQUEST r, NTSTATUS status, size_t len) {
    r->information = len; WdfRequestComplete(r, status);
}
static NTSTATUS queue_submit(WDFREQUEST r, WDFQUEUE q) {
    assert(lock && !r->queued && !r->completed && c.pending_read_count > 0);
    if (fail_submit) return STATUS_UNSUCCESSFUL;
    r->queue = q;
    if (cancel_on_submit) {
        DnReadCanceledOnQueue(q, r);
    } else {
        assert(q->count < 16); q->requests[q->count++] = r; r->queued = 1;
    }
    return STATUS_SUCCESS;
}
static NTSTATUS WdfRequestForwardToIoQueue(WDFREQUEST r, WDFQUEUE q) {
    if (r->queue == q || r->queue->device != q->device) return STATUS_INVALID_DEVICE_REQUEST;
    return queue_submit(r, q);
}
static NTSTATUS WdfRequestRequeue(WDFREQUEST r) { assert(r->queue->manual); return queue_submit(r, r->queue); }
static NTSTATUS WdfIoQueueRetrieveNextRequest(WDFQUEUE q, WDFREQUEST *out) {
    assert(lock);
    if (!q->count) return STATUS_UNSUCCESSFUL;
    *out = q->requests[0]; q->count--;
    memmove(q->requests, q->requests + 1, q->count * sizeof(*q->requests));
    (*out)->queued = 0; return STATUS_SUCCESS;
}
static NTSTATUS WdfRequestRetrieveOutputBuffer(WDFREQUEST r, size_t len, PVOID *out, size_t *cap) {
    if (len > sizeof(r->output)) return STATUS_BUFFER_TOO_SMALL;
    *out = r->output; if (cap) *cap = sizeof(r->output); return STATUS_SUCCESS;
}
static NTSTATUS WdfRequestRetrieveInputBuffer(WDFREQUEST r, size_t len, PVOID *out, size_t *cap) {
    return WdfRequestRetrieveOutputBuffer(r, len, out, cap);
}
static void KeSetEvent(int *event, int increment, int wait) { (void)event; (void)increment; (void)wait; }
static void KeWaitForSingleObject(void *thread, int reason, int mode, int alert, void *timeout) {
    (void)thread; (void)reason; (void)mode; (void)alert; (void)timeout; assert(c.stopping);
}
static void ObDereferenceObject(void *thread) { (void)thread; }
static void PollWorkerThread(PVOID ctx) { (void)ctx; }
static NTSTATUS PsCreateSystemThread(HANDLE *h, int access, OBJECT_ATTRIBUTES *attrs,
                                    void *process, void *id, void (*entry)(PVOID), PVOID ctx) {
    (void)access; (void)process; (void)id; (void)entry; (void)ctx;
    assert(lock && attrs->flags == OBJ_KERNEL_HANDLE);
    if (fail_thread_create) return STATUS_UNSUCCESSFUL;
    *h = &thread_type; return STATUS_SUCCESS;
}
static NTSTATUS ObReferenceObjectByHandle(HANDLE h, int access, void *type,
                                         int mode, PVOID *out, void *info) {
    (void)access; (void)type; (void)mode; (void)info; assert(lock);
    if (fail_thread_reference) return STATUS_UNSUCCESSFUL;
    *out = h; return STATUS_SUCCESS;
}
static NTSTATUS ZwWaitForSingleObject(HANDLE h, int alert, void *timeout) {
    (void)h; (void)alert; (void)timeout; assert(c.stopping && !lock); ++thread_waits; return STATUS_SUCCESS;
}
static void ZwClose(HANDLE h) { (void)h; ++thread_closes; }
static WDFQUEUE WdfDeviceGetDefaultQueue(WDFDEVICE d) { return d->default_queue; }
static void WdfIoQueuePurgeSynchronously(WDFQUEUE q) {
    assert(c.stopping && !c.poll_thread);
    while (q->count) {
        WDFREQUEST r = q->requests[--q->count]; r->queued = 0; DnReadCanceledOnQueue(q, r);
    }
}
static void WdfObjectDelete(WDFDEVICE d) { assert(!pending.count && !c.poll_thread); d->deleted = 1; }
static NTSTATUS DnHardwarePowerOn(DN_KM_CONTEXT *ctx) { (void)ctx; return STATUS_SUCCESS; }
static void DnHardwarePowerOff(DN_KM_CONTEXT *ctx) { (void)ctx; }
static void DnRecordProbe(DN_KM_CONTEXT *ctx, NTSTATUS st) { (void)ctx; (void)st; }
static void DnReadLiveGpios(DN_KM_CONTEXT *ctx, DADA_NFC_SNAPSHOT *snap) { (void)ctx; (void)snap; }

#include "km_queue_handlers.h"

static int read_bytes(void *cookie, uint8_t *out, size_t len) {
    (void)cookie;
    if (len > stream_len - stream_pos) return DN_ERR_NACK;
    memcpy(out, stream + stream_pos, len); stream_pos += len; return DN_OK;
}
static int write_bytes(void *cookie, const uint8_t *bytes, size_t len) {
    (void)cookie; (void)bytes; (void)len; return DN_OK;
}
static void reset_pin(void *cookie, int high) { (void)cookie; (void)high; }
static int irq(void *cookie) { (void)cookie; return stream_pos < stream_len; }
static void sleep_ms(void *cookie, unsigned ms) { (void)cookie; (void)ms; }
static uint64_t now_ms(void *cookie) { (void)cookie; return 0; }
static void setup(void) {
    memset(&c, 0, sizeof(c)); memset(&parent, 0, sizeof(parent));
    memset(&ctrl, 0, sizeof(ctrl)); memset(&incoming, 0, sizeof(incoming));
    memset(&pending, 0, sizeof(pending));
    lock = cancel_on_submit = fail_submit = stop_on_acquire = stop_after_receive = 0;
    fail_thread_create = fail_thread_reference = thread_waits = thread_closes = 0;
    stream_pos = stream_len = 0;
    parent.km = &c; ctrl.control = 1; ctrl.ctx.parent = &parent;
    incoming.device = pending.device = &ctrl; pending.manual = 1;
    ctrl.default_queue = &incoming; c.control_device = &ctrl; c.pending_reads = &pending; c.io_lock = &lock;
    DN_IO io = { &c, write_bytes, read_bytes, reset_pin, irq, sleep_ms, now_ms };
    dn_core_init(&c.core, &io); c.core.running = 1;
}
static void submit(struct request *r) {
    memset(r, 0, sizeof(*r)); r->queue = &incoming;
    DnControlIoctl(&incoming, r, sizeof(r->output), 0, DADA_NFC_READ_FRAME_IOCTL);
    assert(!lock);
}
static void feed(const uint8_t *bytes, size_t len) {
    assert(stream_len + len <= sizeof(stream)); memcpy(stream + stream_len, bytes, len); stream_len += len;
}
static const uint8_t diagnostic[] = { 0x6f, 0x02, 0x02, 0xaa, 0x55 };
static const uint8_t frame[] = { 0x40, 0x00, 0x01, 0x00 };

int main(void) {
    struct request r, stop;
    setup(); submit(&r); TryDeliverRxFrames(&c);
    assert(!r.completed && pending.count == 1 && c.pending_read_count == 1);
    feed(frame, sizeof(frame)); TryDeliverRxFrames(&c);
    assert(r.completed && r.status == STATUS_SUCCESS && r.information == sizeof(frame));
    assert(!memcmp(r.output, frame, sizeof(frame)) && !c.pending_read_count);

    setup(); submit(&r); feed(diagnostic, sizeof(diagnostic)); TryDeliverRxFrames(&c);
    assert(!r.completed && pending.count == 1 && c.pending_read_count == 1);
    feed(frame, sizeof(frame)); TryDeliverRxFrames(&c);
    assert(r.completed && r.status == STATUS_SUCCESS && !c.pending_read_count);

    setup(); cancel_on_submit = 1; submit(&r);
    assert(r.completed && r.status == STATUS_CANCELLED && !c.pending_read_count);
    setup(); submit(&r); cancel_on_submit = 1; feed(diagnostic, sizeof(diagnostic)); TryDeliverRxFrames(&c);
    assert(r.completed && r.status == STATUS_CANCELLED && !c.pending_read_count);
    setup(); fail_submit = 1; submit(&r);
    assert(r.completed && r.status == STATUS_UNSUCCESSFUL && !c.pending_read_count);
    setup(); submit(&r); fail_submit = 1; feed(diagnostic, sizeof(diagnostic)); TryDeliverRxFrames(&c);
    assert(r.completed && r.status == STATUS_UNSUCCESSFUL && !c.pending_read_count);

    setup(); stop_on_acquire = 1; submit(&r);
    assert(r.completed && r.status == STATUS_DEVICE_NOT_READY && !pending.count);
    setup(); submit(&r); feed(diagnostic, sizeof(diagnostic)); stop_after_receive = 1; TryDeliverRxFrames(&c);
    assert(r.completed && r.status == STATUS_CANCELLED && !pending.count && !c.pending_read_count);

    setup(); submit(&r); memset(&stop, 0, sizeof(stop)); stop.queue = &incoming;
    DnControlIoctl(&incoming, &stop, 0, 0, DADA_NFC_SESSION_STOP_IOCTL);
    assert(r.completed && r.status == STATUS_CANCELLED && !c.pending_read_count && !c.core.running);
    setup(); submit(&r); c.poll_thread = &r; DnKmStop(&parent, 0);
    assert(r.completed && !c.pending_read_count && !c.poll_thread && c.stopping);
    submit(&r); assert(r.completed && r.status == STATUS_DEVICE_NOT_READY);
    setup(); submit(&r); c.poll_thread = &r; DestroyControlDevice(&c);
    assert(r.completed && !c.pending_read_count && ctrl.deleted && !c.pending_reads && !c.control_device);
    /* Failed D0 startup never leaves an untracked worker or admits new reads. */
    setup(); fail_thread_create = 1;
    assert(DnKmStart(&parent, 0) == STATUS_UNSUCCESSFUL && c.stopping && !c.poll_thread && !lock);
    assert(!thread_waits && !thread_closes);
    setup(); fail_thread_reference = 1;
    assert(DnKmStart(&parent, 0) == STATUS_UNSUCCESSFUL && c.stopping && !c.poll_thread && !lock);
    assert(thread_waits == 1 && thread_closes == 1);
    submit(&r); assert(r.completed && r.status == STATUS_DEVICE_NOT_READY);
    setup(); assert(DnKmStart(&parent, 0) == STATUS_SUCCESS && !c.stopping && c.poll_thread && !lock);
    assert(!thread_waits && thread_closes == 1); DnKmStop(&parent, 0);
    /* Multiple outstanding reads retain balanced counts through queued cancellation. */
    struct request second, cancelled;
    setup(); submit(&r); submit(&second); submit(&cancelled);
    assert(c.pending_read_count == 3 && pending.count == 3);
    --pending.count; cancelled.queued = 0; DnReadCanceledOnQueue(&pending, &cancelled);
    feed(frame, sizeof(frame)); feed(frame, sizeof(frame)); TryDeliverRxFrames(&c);
    assert(r.completed && second.completed && cancelled.completed && !c.pending_read_count && !pending.count);
    puts("NFC queue ownership, delivery, cancellation and shutdown passed");
    return 0;
}

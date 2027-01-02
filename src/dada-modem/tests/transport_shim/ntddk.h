/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Windows host shim for exercising the production transport lifecycle. */
#ifndef DADA_TRANSPORT_TEST_NTDDK_H
#define DADA_TRANSPORT_TEST_NTDDK_H
#include <windows.h>
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef LONG NTSTATUS;
typedef LONG KIRQL;
typedef LONG64 LONGLONG;
typedef struct { int Type; HANDLE Handle; LONG Refs; } TEST_OBJECT;
typedef TEST_OBJECT KMUTEX;
typedef TEST_OBJECT KEVENT;
typedef KEVENT *PKEVENT;
typedef TEST_OBJECT *PKTHREAD;
typedef union { LONGLONG QuadPart; } PHYSICAL_ADDRESS;
typedef struct { ULONG Attributes; } OBJECT_ATTRIBUTES;
#undef __forceinline
#define __forceinline inline
#undef UNALIGNED
#define UNALIGNED
#define NT_ASSERT assert
#define NT_SUCCESS(s) ((NTSTATUS)(s) >= 0)
#define STATUS_SUCCESS ((NTSTATUS)0)
#undef STATUS_PENDING
#define STATUS_PENDING ((NTSTATUS)0x103)
#undef STATUS_TIMEOUT
#define STATUS_TIMEOUT ((NTSTATUS)0x102)
#undef STATUS_INVALID_PARAMETER
#define STATUS_INVALID_PARAMETER ((NTSTATUS)0xc000000d)
#define STATUS_DEVICE_NOT_READY ((NTSTATUS)0xc00000a3)
#define STATUS_DEVICE_BUSY ((NTSTATUS)0x80000011)
#define STATUS_INSUFFICIENT_RESOURCES ((NTSTATUS)0xc000009a)
#define STATUS_DATA_ERROR ((NTSTATUS)0xc000003e)
#define Executive 0
#define KernelMode 0
#define NotificationEvent 1
#define SynchronizationEvent 0
#define IO_NO_INCREMENT 0
#define POOL_FLAG_NON_PAGED 0
#define PAGE_SIZE 4096u
#define MAXULONG 0xffffffffu
#define OBJ_KERNEL_HANDLE 0x200
#define RtlCompareMemory(p,q,n) (memcmp(p,q,n) ? 0 : (n))
#define KeMemoryBarrier() MemoryBarrier()
#define READ_REGISTER_ULONG(p) (*(p))
#define READ_REGISTER_USHORT(p) (*(p))
#define READ_REGISTER_UCHAR(p) (*(p))
#define WRITE_REGISTER_ULONG(p,v) (*(p)=(v))
#define WRITE_REGISTER_USHORT(p,v) (*(p)=(v))
#define InitializeObjectAttributes(p,n,a,r,s) ((p)->Attributes=(a))

static LONG test_fail_alloc, test_fail_map, test_fail_thread, test_fail_reference;
static LONG test_alloc_calls, test_map_calls, test_allocations, test_mappings;
static volatile LONG test_threads, test_max_threads, test_thread_creates;
static volatile LONG test_pause_alloc, test_alloc_entered, test_waiters;
static volatile LONG test_pause_delay, test_delay_entered;
static HANDLE test_events[8192];
static ULONG test_event_count;
static PVOID test_thread_type;
static PVOID *PsThreadType = &test_thread_type;

static void KeInitializeSpinLock(KSPIN_LOCK *lock) { *lock=0; }
static void KeAcquireSpinLock(KSPIN_LOCK *lock, KIRQL *irql) {
    *irql=0;
    while (InterlockedCompareExchange((volatile LONG *)lock,1,0)) Sleep(0);
}
static void KeReleaseSpinLock(KSPIN_LOCK *lock, KIRQL irql) { (void)irql; InterlockedExchange((volatile LONG *)lock,0); }
static void KeInitializeMutex(KMUTEX *m, ULONG level) {
    (void)level; m->Type=1; m->Handle=CreateMutexW(NULL,FALSE,NULL); assert(m->Handle);
    test_events[test_event_count++]=m->Handle;
}
static LONG KeReleaseMutex(KMUTEX *m, BOOLEAN wait) { (void)wait; assert(ReleaseMutex(m->Handle)); return 0; }
static void KeInitializeEvent(KEVENT *e, int type, BOOLEAN signalled) {
    e->Type=2; e->Handle=CreateEventW(NULL,type==NotificationEvent,signalled,NULL); assert(e->Handle);
    test_events[test_event_count++]=e->Handle;
}
static LONG KeSetEvent(KEVENT *e, int increment, BOOLEAN wait) {
    (void)increment; (void)wait; assert(SetEvent(e->Handle)); return 0;
}
static void KeClearEvent(KEVENT *e) { assert(ResetEvent(e->Handle)); }
static NTSTATUS KeWaitForSingleObject(PVOID ptr, int reason, int mode, BOOLEAN alert, LARGE_INTEGER *timeout) {
    (void)reason; (void)mode; (void)alert;
    TEST_OBJECT *o=ptr;
    DWORD ms=timeout ? (DWORD)(-timeout->QuadPart/10000LL) : INFINITE;
    if (o->Type==2 && timeout) InterlockedIncrement(&test_waiters);
    DWORD result=WaitForSingleObject(o->Handle,ms);
    if (o->Type==2 && timeout) InterlockedDecrement(&test_waiters);
    assert(result==WAIT_OBJECT_0 || result==WAIT_ABANDONED || result==WAIT_TIMEOUT);
    return result==WAIT_TIMEOUT ? STATUS_TIMEOUT : STATUS_SUCCESS;
}
static ULONGLONG KeQueryInterruptTime(void) { return GetTickCount64()*10000ULL; }
static NTSTATUS KeDelayExecutionThread(int mode, BOOLEAN alert, LARGE_INTEGER *delay) {
    (void)mode; (void)alert; InterlockedIncrement(&test_delay_entered);
    while(test_pause_delay) Sleep(1);
    Sleep((DWORD)(-delay->QuadPart/10000LL)); return STATUS_SUCCESS;
}
static void KeStallExecutionProcessor(ULONG us) { (void)us; }
static PVOID ExAllocatePool2(ULONG flags, SIZE_T size, ULONG tag) {
    (void)flags; (void)tag;
    InterlockedIncrement(&test_alloc_entered);
    while (test_pause_alloc) Sleep(1);
    if (++test_alloc_calls==test_fail_alloc) return NULL;
    PVOID p=calloc(1,size); assert(p); test_allocations++; return p;
}
static void ExFreePoolWithTag(PVOID p, ULONG tag) { (void)tag; test_allocations--; free(p); }
static PVOID MmMapIoSpaceEx(PHYSICAL_ADDRESS pa, SIZE_T size, ULONG flags) {
    (void)pa; (void)flags;
    if (++test_map_calls==test_fail_map) return NULL;
    PVOID p=calloc(1,size); assert(p); test_mappings++; return p;
}
static void MmUnmapIoSpace(PVOID p, SIZE_T size) { (void)size; test_mappings--; free(p); }
static NTSTATUS PoRegisterPowerSettingCallback(PVOID device, LPCGUID guid,
    NTSTATUS (NTAPI *callback)(LPCGUID,PVOID,ULONG,PVOID), PVOID ctx, PVOID *handle) {
    (void)device; (void)guid; (void)callback; (void)ctx; *handle=(PVOID)1; return STATUS_SUCCESS;
}
static NTSTATUS PoUnregisterPowerSettingCallback(PVOID handle) { (void)handle; return STATUS_SUCCESS; }
typedef struct { void (*Entry)(PVOID); PVOID Context; } TEST_THREAD_START;
static DWORD WINAPI test_thread_start(PVOID ctx) {
    TEST_THREAD_START start=*(TEST_THREAD_START*)ctx; free(ctx);
    LONG active=InterlockedIncrement(&test_threads); assert(active==1);
    if(active>test_max_threads) InterlockedExchange(&test_max_threads,active);
    start.Entry(start.Context);
    assert(0); return 0;
}
static NTSTATUS PsCreateSystemThread(HANDLE *handle, ULONG access, OBJECT_ATTRIBUTES *attrs,
    HANDLE process, PVOID client, void (*entry)(PVOID), PVOID ctx) {
    (void)access; (void)process; (void)client; assert(attrs && (attrs->Attributes & OBJ_KERNEL_HANDLE));
    if(test_fail_thread) return STATUS_INSUFFICIENT_RESOURCES;
    TEST_OBJECT *o=calloc(1,sizeof(*o)); assert(o); o->Type=3; o->Refs=1;
    TEST_THREAD_START *start=malloc(sizeof(*start)); assert(start); start->Entry=entry; start->Context=ctx;
    o->Handle=CreateThread(NULL,0,test_thread_start,start,0,NULL); assert(o->Handle);
    InterlockedIncrement(&test_thread_creates); *handle=(HANDLE)o; return STATUS_SUCCESS;
}
static NTSTATUS ObReferenceObjectByHandle(HANDLE h, ULONG access, PVOID type, int mode, PVOID *out, PVOID info) {
    (void)access; (void)type; (void)mode; (void)info;
    if(test_fail_reference) { *out=(PVOID)(uintptr_t)0xdeadbeef; return STATUS_INSUFFICIENT_RESOURCES; }
    TEST_OBJECT *o=(TEST_OBJECT*)h; InterlockedIncrement(&o->Refs); *out=o; return STATUS_SUCCESS;
}
static void ObDereferenceObject(PVOID p) {
    TEST_OBJECT *o=p;
    if(!InterlockedDecrement(&o->Refs)) { assert(CloseHandle(o->Handle)); free(o); }
}
static NTSTATUS ZwClose(HANDLE h) { ObDereferenceObject(h); return STATUS_SUCCESS; }
static NTSTATUS ZwWaitForSingleObject(HANDLE h, BOOLEAN alert, LARGE_INTEGER *timeout) {
    return KeWaitForSingleObject(h,0,0,alert,timeout);
}
static void PsTerminateSystemThread(NTSTATUS status) {
    InterlockedDecrement(&test_threads); ExitThread((DWORD)status);
}
#endif

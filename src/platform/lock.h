#pragma once
#if !defined(_NTIFS_) && !defined(_NTDDK_)
#include <ntddk.h>
#endif

#ifndef _NTIFS_
NTSYSCALLAPI NTSTATUS NTAPI ZwCreateEvent(
    _Out_ PHANDLE EventHandle,
    _In_ ACCESS_MASK DesiredAccess,
    _In_opt_ POBJECT_ATTRIBUTES ObjectAttributes,
    _In_ EVENT_TYPE EventType,
    _In_ BOOLEAN InitialState
);
#endif

typedef struct {
    HANDLE Handle;
    PKEVENT Event;
    PVOID Owner;
    BOOLEAN Owned;
} PLATFORM_LOCK_GUARD;

static __inline NTSTATUS PlatformNamedEventAcquire(PLATFORM_LOCK_GUARD *guard, PCWSTR eventName, LONGLONG timeout100ns) {
    if(!guard || KeGetCurrentIrql()!=PASSIVE_LEVEL || guard->Handle || guard->Owned)return STATUS_INVALID_DEVICE_STATE;

    UNICODE_STRING name;
    RtlInitUnicodeString(&name,eventName);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa,&name,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE|OBJ_OPENIF,NULL,NULL);
    KeEnterCriticalRegion();
    NTSTATUS status=ZwCreateEvent(&guard->Handle,EVENT_ALL_ACCESS,&oa,SynchronizationEvent,TRUE);
    if(!NT_SUCCESS(status)) {
        guard->Handle=NULL;guard->Event=NULL;
        KeLeaveCriticalRegion();return status;
    }
    status=ObReferenceObjectByHandle(guard->Handle,EVENT_ALL_ACCESS,*ExEventObjectType,KernelMode,(PVOID *)&guard->Event,NULL);
    if(!NT_SUCCESS(status)) {
        ZwClose(guard->Handle);guard->Handle=NULL;guard->Event=NULL;
        KeLeaveCriticalRegion();return status;
    }
    LARGE_INTEGER timeout;timeout.QuadPart=timeout100ns;
    status=KeWaitForSingleObject(guard->Event,Executive,KernelMode,FALSE,&timeout);
    if(status!=STATUS_SUCCESS) {
        ObDereferenceObject(guard->Event);
        ZwClose(guard->Handle);guard->Handle=NULL;guard->Event=NULL;
        KeLeaveCriticalRegion();return status==STATUS_TIMEOUT?STATUS_IO_TIMEOUT:status;
    }
    guard->Owner=KeGetCurrentThread();guard->Owned=TRUE;return STATUS_SUCCESS;
}

static __inline NTSTATUS PlatformLockAcquire(PLATFORM_LOCK_GUARD *guard,BOOLEAN smmu) {
    return PlatformNamedEventAcquire(guard,smmu?L"\\Device\\AnyLaySys.AppsSmmu.Serialization.v1":L"\\Device\\AnyLaySys.AppsRsc.Drv2.Serialization.v1",-5000000LL);
}

static __inline NTSTATUS PlatformPilLockAcquire(PLATFORM_LOCK_GUARD *guard) {
    return PlatformNamedEventAcquire(guard,L"\\Device\\DadaWoa.QcomScmPil.Serialization.v1",-300000000LL);
}

static __inline NTSTATUS PlatformGpuMpssBootLockAcquire(PLATFORM_LOCK_GUARD *guard) {
    return PlatformNamedEventAcquire(guard,L"\\Device\\DadaWoa.GpuMpssBoot.Serialization.v1",-300000000LL);
}

static __inline NTSTATUS PlatformWcnRadioLockAcquire(PLATFORM_LOCK_GUARD *guard) {
    return PlatformNamedEventAcquire(guard,L"\\Device\\DadaWoa.Wcn7861Boot.Serialization.v1",-300000000LL);
}

/*
 * Cross-driver serialization locks for Xiaomi 15 (SM8750 / dada).
 * Lock hierarchy (prevent AB-BA deadlocks):
 *   Outer boot/subsystem locks (WcnRadio, GpuMpssBoot) may wrap inner hardware
 *   locks, never the reverse. Inner hardware locks (AppsRsc, AppsSmmu, GccVote,
 *   QcomScmPil) guard short critical sections and must not nest inside each other.
 */
static __inline NTSTATUS PlatformGccVoteLockAcquire(PLATFORM_LOCK_GUARD *guard) {
    return PlatformNamedEventAcquire(guard,L"\\Device\\DadaWoa.GccVote.Serialization.v1",-5000000LL);
}

static __inline NTSTATUS PlatformLockRelease(PLATFORM_LOCK_GUARD *guard) {
    if(!guard || !guard->Owned)return STATUS_SUCCESS;
    if(guard->Owner!=KeGetCurrentThread())return STATUS_RESOURCE_NOT_OWNED;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    KeSetEvent(guard->Event,IO_NO_INCREMENT,FALSE);
    ObDereferenceObject(guard->Event);
    NTSTATUS status=ZwClose(guard->Handle);
    guard->Handle=NULL;guard->Event=NULL;guard->Owner=NULL;guard->Owned=FALSE;
    KeLeaveCriticalRegion();return status;
}

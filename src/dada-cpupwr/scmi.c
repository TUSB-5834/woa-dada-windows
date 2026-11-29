#include "cpupower.h"
#include "protocol.h"

static ULONG Read(ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(Sm.Mailbox + offset));
}
static VOID Write(ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(Sm.Mailbox + offset), value);
}

/* Only the worker and initialization path enter this passive-level transport.
 * The mailbox is shared with firmware: never overwrite an occupied channel,
 * including after a timeout, and validate every response's token and length.
 */
static NTSTATUS RequestOnce(ULONG command, ULONG domain, ULONG index, SM_REPLY *reply) {
    ULONG bytes, header, status, i;
    LARGE_INTEGER begin, frequency, now, delay;
    NTSTATUS result = STATUS_SUCCESS;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || domain >= 2)
        return STATUS_INVALID_PARAMETER;
    switch (command) {
    case 0:
    case 1:
        bytes = 0;
        break;
    case 3:
    case 6:
    case 8:
        bytes = 4;
        break;
    case 4:
        bytes = 8;
        if (index >= SM_LEVEL_COUNT)
            return STATUS_INVALID_PARAMETER;
        break;
    case 7:
        bytes = 8;
        if (index >= SM_LEVEL_COUNT)
            return STATUS_ACCESS_DENIED;
        break;
    default:
        return STATUS_ACCESS_DENIED;
    }
    if (command == 7 && !Sm.Runtime)
        return STATUS_ACCESS_DENIED;
    Sm.LastCommand = command;
    Sm.LastDomain = domain;
    Sm.LastIndex = index;
    Sm.Queries++;
    Sm.LastFirmwareStatus = MINLONG;
    RtlZeroMemory(reply, sizeof(*reply));
    /* Initialization precedes the worker; all runtime requests use that one
       worker, so no second host-side transport lock is needed. */
    status = Read(4);
    if (!(status & 1) || (status & 2)) {
        result = STATUS_DEVICE_BUSY;
        goto done;
    }
    header = command | (0x13u << 10) | ((++Sm.Token & 1023u) << 18);
    Write(4, 0);
    Write(16, 0);
    Write(20, 4 + bytes);
    Write(24, header);
    if (bytes >= 4)
        Write(28, domain);
    if (bytes == 8)
        Write(32, index);
    KeMemoryBarrier();
    WRITE_REGISTER_ULONG((PULONG)(Sm.Doorbell + 0x104), header);
    begin = KeQueryPerformanceCounter(&frequency);
    delay.QuadPart = -1000;
    for (;;) {
        status = Read(4);
        if (status & 3)
            break;
        now = KeQueryPerformanceCounter(NULL);
        if (now.QuadPart - begin.QuadPart > frequency.QuadPart / 10) {
            result = STATUS_IO_TIMEOUT;
            goto done;
        }
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    KeMemoryBarrier();
    bytes = Read(20);
    if (!SmReplyValid(status, Read(24), header, bytes)) {
        result = STATUS_DEVICE_PROTOCOL_ERROR;
        goto done;
    }
    reply->Count = (bytes - 8) / 4;
    for (i = 0; i < reply->Count; i++)
        reply->Words[i] = Read(32 + i * 4);
    Sm.LastFirmwareStatus = (LONG)Read(28);
    if (Sm.LastFirmwareStatus != 0)
        result = SmFirmwareBusy(Sm.LastFirmwareStatus) ? STATUS_DEVICE_BUSY : STATUS_UNSUCCESSFUL;
done:
    Sm.LastResult = result;
    return result;
}

VOID SmRecordError(ULONG command, ULONG domain, ULONG index, NTSTATUS result, LONG firmware) {
    Sm.ErrorCommand = command;
    Sm.ErrorDomain = domain;
    Sm.ErrorIndex = index;
    Sm.ErrorResult = result;
    Sm.ErrorFirmwareStatus = firmware;
    Sm.Errors++;
}

NTSTATUS SmScmiRequest(ULONG command, ULONG domain, ULONG index, SM_REPLY *reply) {
    NTSTATUS result;
    LARGE_INTEGER delay;
    delay.QuadPart = -10000;
    for (ULONG attempt = 0;; attempt++) {
        result = RequestOnce(command, domain, index, reply);
        if (NT_SUCCESS(result))
            return result;
        SmRecordError(command, domain, index, result, Sm.LastFirmwareStatus);
        if (result != STATUS_DEVICE_BUSY || attempt >= 2)
            return result;
        /* Never reset a busy/error channel. A retry starts only when the
         * firmware has released the slot; setters repeat the same level. */
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
}

NTSTATUS SmScmiSet(ULONG domain, ULONG index) {
    SM_REPLY reply;
    NTSTATUS status;
    if (domain >= 2)
        return STATUS_INVALID_PARAMETER;
    status = SmScmiRequest(7, domain, index, &reply);
    Sm.Sets++;
    InterlockedExchange(&Sm.Applied[domain], NT_SUCCESS(status) ? (LONG)index : -1);
    return status;
}

NTSTATUS SmScmiInitialize(VOID) {
    PHYSICAL_ADDRESS address;
    SM_REPLY reply;
    ULONG domain, index;
    NTSTATUS status;
    address.QuadPart = 0x17b4e000;
    Sm.Mailbox = MmMapIoSpaceEx(address, 4096, PAGE_READWRITE | PAGE_NOCACHE);
    address.QuadPart = 0x17830000;
    Sm.Doorbell = MmMapIoSpaceEx(address, 4096, PAGE_READWRITE | PAGE_NOCACHE);
    if (!Sm.Mailbox || !Sm.Doorbell)
        return STATUS_INSUFFICIENT_RESOURCES;
    status = SmScmiRequest(0, 0, 0, &reply);
    if (!NT_SUCCESS(status) || !reply.Count || reply.Words[0] != 0x40000)
        return STATUS_NOT_SUPPORTED;
    status = SmScmiRequest(1, 0, 0, &reply);
    if (!NT_SUCCESS(status) || !reply.Count || (reply.Words[0] & 65535) != 2)
        return STATUS_NOT_SUPPORTED;
    for (domain = 0; domain < 2; domain++) {
        status = SmScmiRequest(3, domain, 0, &reply);
        if (!NT_SUCCESS(status) || reply.Count < 4 || (reply.Words[0] & 0x42000000) != 0x42000000)
            return STATUS_NOT_SUPPORTED;
        Sm.NominalKhz[domain] = reply.Words[2];
        if (Sm.NominalKhz[domain] < SmFrequencyKhz[domain][0] ||
            Sm.NominalKhz[domain] > SmFrequencyKhz[domain][15])
            return STATUS_NOT_SUPPORTED;
        for (index = 0; index < SM_LEVEL_COUNT; index++) {
            status = SmScmiRequest(4, domain, index, &reply);
            if (!NT_SUCCESS(status) || reply.Count < 6 || !(reply.Words[0] & 0xfff) ||
                reply.Words[4] != SmFrequencyKhz[domain][index] || reply.Words[5] != index)
                return STATUS_NOT_SUPPORTED;
            Sm.FirmwareKhz[domain][index] = reply.Words[4];
        }
        Sm.Ceiling[domain] = SM_LEVEL_COUNT - 1;
        Sm.Desired[domain] = 0;
        Sm.Applied[domain] = -1;
    }
    ULONG bytes = 0;
    status = ZwQuerySystemInformation(8, Sm.Previous, sizeof(Sm.Previous), &bytes);
    if (!NT_SUCCESS(status))
        return status;
    if (bytes != sizeof(Sm.Previous))
        return STATUS_INFO_LENGTH_MISMATCH;
    Sm.LastSample = KeQueryInterruptTime();
    return STATUS_SUCCESS;
}
NTSTATUS SmObserve(VOID) {
    NTSTATUS result = STATUS_SUCCESS;
    for (ULONG d = 0; d < 2; d++) {
        SM_REPLY reply;
        NTSTATUS status = SmScmiRequest(8, d, 0, &reply);
        if (!NT_SUCCESS(status)) {
            if (NT_SUCCESS(result)) result = status;
            continue;
        }
        if (reply.Count < 1 || reply.Words[0] >= SM_LEVEL_COUNT) {
            SmRecordError(8, d, 0, STATUS_DEVICE_PROTOCOL_ERROR, Sm.LastFirmwareStatus);
            result = STATUS_DEVICE_PROTOCOL_ERROR;
            continue;
        }
        ULONG level = reply.Words[0];
        InterlockedExchange((volatile LONG *)&Sm.ObservedLevel[d], (LONG)level);
        InterlockedExchange((volatile LONG *)&Sm.ObservedKhz[d], (LONG)Sm.FirmwareKhz[d][level]);
    }
    if (NT_SUCCESS(result)) Sm.LastObservation = KeQueryInterruptTime();
    return result;
}
VOID SmScmiClose(VOID) {
    if (Sm.Mailbox)
        MmUnmapIoSpace(Sm.Mailbox, 4096);
    if (Sm.Doorbell)
        MmUnmapIoSpace(Sm.Doorbell, 4096);
    Sm.Mailbox = Sm.Doorbell = NULL;
}

#include <ntifs.h>

static ULONG Read(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}
static VOID Write(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(base + offset), value);
}
static NTSTATUS Packet(PUCHAR base, ULONG header, BOOLEAN receive, PULONG irq) {
    if (Read(base, 8) & 2) return STATUS_DEVICE_BUSY;
    ULONG control = Read(base, 4);
    if ((control & 7) != 5 || Read(base, 0) != 0x20090000) return STATUS_DEVICE_NOT_READY;
    static const ULONG offsets[] = {0x11c, 4, 0x3c, 0x84, 0x100, 0x104, 0x110, 0x15c, 0x390, 0x4c};
    ULONG saved[RTL_NUMBER_OF(offsets)];
    for (ULONG i = 0; i < RTL_NUMBER_OF(offsets); i++) saved[i] = Read(base, offsets[i]);
    if (saved[7]) return STATUS_DEVICE_BUSY;
    if (receive) {
        Write(base, 0x1d4, 1);
        Write(base, 0x1d4, 0);
    }
    Write(base, 0x11c, saved[0] | 0x200b3f);
    Write(base, 0x84, (saved[3] & ~0xf000fu) | 0x1004);
    Write(base, 0x100, 0);
    Write(base, 0x104, 0);
    Write(base, 0x110, (saved[6] & 0xaaaaaaaau) | 0x100001);
    Write(base, 0x15c, 0x30006);
    Write(base, 0x17c, header);
    // Qualcomm FIFO requires an extra zero DWORD for an odd word count.
    Write(base, 0x17c, 0);
    Write(base, 0x3c, (saved[2] & 0x00ffffffu) | 0x14000000u);
    Write(base, 0x390, saved[8] & ~2u);
    Write(base, 0x4c, 4);
    KeMemoryBarrier();
    Write(base, 0x90, 1);
    NTSTATUS status = STATUS_IO_TIMEOUT;
    ULONGLONG deadline = KeQueryInterruptTime() + 1000000;
    LARGE_INTEGER pause;
    pause.QuadPart = -10000;
    do {
        *irq = Read(base, 0x110);
        if (*irq & 1) { status = STATUS_SUCCESS; break; }
        KeDelayExecutionThread(KernelMode, FALSE, &pause);
    } while (KeQueryInterruptTime() < deadline);
    // No engine or PHY reset. Only drain the FIFO once DMA is no longer active.
    if (!(Read(base, 8) & 2)) {
        Write(base, 0x15c, 0);
        Write(base, 0x1ec, 1);
        KeStallExecutionProcessor(1);
        Write(base, 0x1ec, 0);
    }
    for (ULONG i = RTL_NUMBER_OF(offsets); i--;) {
        if (offsets[i] == 0x110) Write(base, offsets[i], (saved[i] & 0xaaaaaaaau) | 0x100001);
        else Write(base, offsets[i], saved[i]);
    }
    return status;
}

NTSTATUS DadaPanelRead(UCHAR command, PULONG response, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL ||
        (command != 0x0a && command != 0x52 && command != 0xda && command != 0xdb && command != 0xdc))
        return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = Packet(base, 0x80370002, FALSE, irq); // Set maximum return size to two bytes.
    if (NT_SUCCESS(status)) status = Packet(base, 0xa0060000u | command, TRUE, irq);
    for (ULONG i = 0; i < 4; i++) response[i] = Read(base, 0x6c + 4 * i);
    if (NT_SUCCESS(status) && !(response[0] | response[1] | response[2] | response[3])) status = STATUS_IO_TIMEOUT;
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

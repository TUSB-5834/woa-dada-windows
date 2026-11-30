#include <ntifs.h>

/* Physical panel TE input, GPIO86 from the stock primary-display DT. Read
 * only: never change mux, direction, interrupt configuration or acknowledge. */
NTSTATUS DadaMeasureTe(PULONG out) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    PHYSICAL_ADDRESS address;
    address.QuadPart = 0xf156000;
    PUCHAR gpio = MmMapIoSpaceEx(address, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    if (!gpio) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG cfg = READ_REGISTER_ULONG((PULONG)gpio);
    out[10] = cfg;
    // SM8750 gpio86 mux1 is mdp_vsync input; mux2/3 are clock outputs.
    if (cfg == MAXULONG || ((cfg >> 2) & 15) != 1 || (cfg & (1u << 9))) {
        MmUnmapIoSpace(gpio, 0x1000);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    ULONGLONG periods[128], previous = 0;
    ULONG count = 0, level = READ_REGISTER_ULONG((PULONG)(gpio + 4)) & 1;
    LARGE_INTEGER frequency;
    ULONGLONG start = (ULONGLONG)KeQueryPerformanceCounter(&frequency).QuadPart;
    ULONGLONG now = start, deadline = start + (ULONGLONG)frequency.QuadPart / 2;
    while (now < deadline) {
        ULONG next = READ_REGISTER_ULONG((PULONG)(gpio + 4)) & 1;
        now = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        if (next && !level) {
            out[4]++;
            if (previous && count < RTL_NUMBER_OF(periods)) periods[count++] = now - previous;
            previous = now;
        }
        out[11]++;
        out[12] += next;
        level = next;
        KeStallExecutionProcessor(20);
    }
    ULONGLONG duration = (now - start) * 10000000 / (ULONGLONG)frequency.QuadPart;
    out[5] = (ULONG)duration; out[6] = (ULONG)(duration >> 32);
    for (ULONG i = 1; i < count; i++) {
        ULONGLONG v = periods[i]; ULONG j = i;
        while (j && periods[j - 1] > v) { periods[j] = periods[j - 1]; j--; }
        periods[j] = v;
    }
    if (count) {
        out[7] = (ULONG)(periods[count / 2] * 10000000 / (ULONGLONG)frequency.QuadPart);
        out[8] = (ULONG)(periods[0] * 10000000 / (ULONGLONG)frequency.QuadPart);
        out[9] = (ULONG)(periods[count - 1] * 10000000 / (ULONGLONG)frequency.QuadPart);
    }
    MmUnmapIoSpace(gpio, 0x1000);
    // A 0.5 s window sees 10-11 intervals at 24 Hz; require at least 8 to avoid edge-phase flake.
    return count >= 8 ? STATUS_SUCCESS : STATUS_DEVICE_NOT_READY;
}

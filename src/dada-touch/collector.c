/* SPDX-License-Identifier: GPL-3.0-or-later */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "drv/public.h"

static char buffer[2048];
static DADA_TOUCH_SNAPSHOT snapshot;
static unsigned used;
static void text(const char *s) { while (*s && used < sizeof(buffer)) buffer[used++] = *s++; }
static void number(uint32_t value)
{
    char digits[10]; unsigned count = 0;
    do { digits[count++] = (char)('0' + value % 10); value /= 10; } while (value);
    while (count && used < sizeof(buffer)) buffer[used++] = digits[--count];
}
static void field(const char *name, uint32_t value)
{
    text(",\""); text(name); text("\":"); number(value);
}
void mainCRTStartup(void)
{
    HANDLE device = CreateFileW(L"\\\\.\\DadaTouchDiag", GENERIC_READ,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    DWORD bytes = 0, error = 0, written;
    if (device == INVALID_HANDLE_VALUE) error = GetLastError();
    else {
        if (!DeviceIoControl(device, DADA_TOUCH_SNAPSHOT_IOCTL, NULL, 0,
                             &snapshot, sizeof(snapshot), &bytes, NULL)) error = GetLastError();
        CloseHandle(device);
    }
    text("{\"collectorVersion\":2");
    if (!error && (bytes != sizeof(snapshot) || snapshot.size != sizeof(snapshot) || snapshot.version != DADA_TOUCH_SNAPSHOT_VERSION))
        error = ERROR_INVALID_DATA;
    field("error", error);
    if (!error) {
        field("stage", snapshot.stage); field("lastStatus", snapshot.last_status); field("ready", snapshot.ready);
        field("gpiInstance", snapshot.gpi_instance); field("sourceClockHz", snapshot.source_clock_hz);
        field("spiDivider", snapshot.spi_divider); field("messages", snapshot.messages);
        field("frames", snapshot.frames); field("invalidFrames", snapshot.invalid_frames);
        field("reportsDelivered", snapshot.reports_delivered); field("maxX", snapshot.max_x);
        field("maxY", snapshot.max_y); field("maxContacts", snapshot.max_contacts);
        field("firmwareBuild", snapshot.firmware_build); field("lastCommand", snapshot.last_command);
        field("lastResponse", snapshot.last_response); field("lastLength", snapshot.last_length);
        field("transport", snapshot.transport); field("fifoDisabled", snapshot.fifo_disabled);
        field("txDepth", snapshot.tx_depth); field("rxDepth", snapshot.rx_depth);
        field("fifoReason", snapshot.fifo_reason); field("fifoIrq", snapshot.fifo_irq);
        field("fifoRxStatus", snapshot.fifo_rx_status); field("fifoTxBytes", snapshot.fifo_tx_bytes);
        field("fifoRxBytes", snapshot.fifo_rx_bytes);
        text(",\"partNumber\":\"");
        for (unsigned i = 0; i < sizeof(snapshot.part_number) && snapshot.part_number[i]; i++) {
            char c = snapshot.part_number[i];
            if (c < 32 || c > 126 || c == '"' || c == '\\') c = '?';
            if (used < sizeof(buffer)) buffer[used++] = c;
        }
        text("\"");
    }
    text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buffer, used, &written, NULL);
    ExitProcess(error ? 1 : 0);
}

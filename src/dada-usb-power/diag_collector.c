#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "diag_public.h"

typedef struct { char data[4096]; DWORD used; BOOL failed; } JSON_LINE;
static void literal(JSON_LINE *line, const char *text)
{
    while (*text && line->used < sizeof(line->data)) line->data[line->used++] = *text++;
    if (*text) line->failed = TRUE;
}
static void number(JSON_LINE *line, uint32_t value)
{
    char digits[10]; unsigned count = 0;
    do { digits[count++] = (char)('0' + value % 10); value /= 10; } while (value);
    while (count) {
        if (line->used == sizeof(line->data)) { line->failed = TRUE; return; }
        line->data[line->used++] = digits[--count];
    }
}
static BOOL write_all(HANDLE handle, const char *data, DWORD size)
{
    DWORD written;
    if (handle == INVALID_HANDLE_VALUE || !handle) return FALSE;
    while (size) {
        if (!WriteFile(handle, data, size, &written, NULL) || written == 0) return FALSE;
        data += written; size -= written;
    }
    return TRUE;
}
static void emit(HANDLE file, HANDLE console, JSON_LINE *line)
{
    if (line->failed) ExitProcess(4);
    if (!write_all(file, line->data, line->used) || !FlushFileBuffers(file)) ExitProcess(5);
    if (console && console != INVALID_HANDLE_VALUE) write_all(console, line->data, line->used);
}
#ifndef DADA_DIAG_SAMPLE_COUNT
#define DADA_DIAG_SAMPLE_COUNT 60u
#endif
#ifdef DADA_DIAG_HOST_TEST
int main(void)
#else
void mainCRTStartup(void)
#endif
{
    static WCHAR log_path[1024];
    static const WCHAR default_path[] = L"dada-usb-diag.jsonl";
    DWORD path_size = GetEnvironmentVariableW(L"DADA_DIAG_LOG_PATH", log_path, 1024);
    HANDLE file, console, device = INVALID_HANDLE_VALUE;
    DWORD index, word, bytes, error;
    static DADA_DIAG_SNAPSHOT snapshot;
    static JSON_LINE line;
    if (path_size >= 1024) ExitProcess(2);
    if (!path_size) {
        for (index = 0; index < sizeof(default_path) / sizeof(default_path[0]); ++index)
            log_path[index] = default_path[index];
    }
    file = CreateFileW(log_path, GENERIC_WRITE, FILE_SHARE_READ, NULL, CREATE_NEW,
                       FILE_ATTRIBUTE_NORMAL | FILE_FLAG_WRITE_THROUGH, NULL);
    if (file == INVALID_HANDLE_VALUE) ExitProcess(3);
    console = GetStdHandle(STD_OUTPUT_HANDLE);
    line.used = 0; line.failed = FALSE;
    literal(&line, "{\"schemaVersion\":1,\"mode\":\"SMEM-read-only\",\"driverWritesEnabled\":false}\r\n");
    emit(file, console, &line);
    /* Keep a record of missing PnP/driver state; do not interpret it as a
     * failed ADSP handshake. The collector sends no power/config commands. */
    for (index = 0; index < DADA_DIAG_SAMPLE_COUNT; ++index) {
        if (device == INVALID_HANDLE_VALUE)
            device = CreateFileW(L"\\\\.\\DadaUsbDiag", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                  NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        error = device == INVALID_HANDLE_VALUE ? GetLastError() : ERROR_SUCCESS;
        bytes = 0;
        if (error == ERROR_SUCCESS && !DeviceIoControl(device, DADA_DIAG_IOCTL_SNAPSHOT,
                NULL, 0, &snapshot, sizeof(snapshot), &bytes, NULL)) {
            error = GetLastError(); CloseHandle(device); device = INVALID_HANDLE_VALUE;
        }
        if (error == ERROR_SUCCESS && (bytes != sizeof(snapshot) ||
                snapshot.size != sizeof(snapshot) || snapshot.version != DADA_DIAG_VERSION))
            error = ERROR_INVALID_DATA;
        line.used = 0; line.failed = FALSE;
        literal(&line, "{\"sample\":"); number(&line, index);
        literal(&line, ",\"win32Error\":"); number(&line, error);
        if (error == ERROR_SUCCESS) {
            literal(&line, ",\"generation\":"); number(&line, snapshot.generation);
            literal(&line, ",\"windowsBuild\":"); number(&line, snapshot.windows_build);
            literal(&line, ",\"attachResult\":"); number(&line, snapshot.attach_result);
            literal(&line, ",\"tocMagic\":"); number(&line, snapshot.toc_magic);
            literal(&line, ",\"tocVersion\":"); number(&line, snapshot.toc_version);
            literal(&line, ",\"tocEntries\":"); number(&line, snapshot.toc_entries);
            literal(&line, ",\"partition\":"); number(&line, snapshot.partition);
            literal(&line, ",\"partitionSize\":"); number(&line, snapshot.partition_size);
            literal(&line, ",\"freeUncached\":"); number(&line, snapshot.free_uncached);
            literal(&line, ",\"freeCached\":"); number(&line, snapshot.free_cached);
            literal(&line, ",\"unexpectedWrites\":"); number(&line, snapshot.unexpected_writes);
            literal(&line, ",\"rangeErrors\":"); number(&line, snapshot.range_errors);
            literal(&line, ",\"items\":[");
            for (word = 0; word < DADA_DIAG_ITEM_COUNT; ++word) {
                DADA_DIAG_ITEM *item = &snapshot.items[word]; unsigned header;
                if (word) literal(&line, ",");
                literal(&line, "{\"id\":"); number(&line, item->item);
                literal(&line, ",\"result\":"); number(&line, item->result);
                literal(&line, ",\"offset\":"); number(&line, item->offset);
                literal(&line, ",\"size\":"); number(&line, item->size);
                literal(&line, ",\"headerWordCount\":"); number(&line, item->header_word_count);
                literal(&line, ",\"header\":[");
                for (header = 0; header < 4; ++header) {
                    if (header) literal(&line, ",");
                    number(&line, item->header[header]);
                }
                literal(&line, "]}");
            }
            literal(&line, "]");
        }
        literal(&line, "}\r\n"); emit(file, console, &line);
        if (index + 1 != DADA_DIAG_SAMPLE_COUNT) Sleep(1000);
    }
    if (device != INVALID_HANDLE_VALUE) CloseHandle(device);
    CloseHandle(file); ExitProcess(0);
}
